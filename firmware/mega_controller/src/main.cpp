// Arduino Mega 2560 low-level controller for the IGVC rover.
// One USB-Serial link (115200 8N1) carries every frame; see docs/mega_protocol.md section 4.
//
// STATUS: compiles; NOT bench-tested. Unverified until a board is wired: pin map, 20 kHz PWM output,
// watchdog and E-stop behaviour, servo motion, BNO085 on 5 V I2C, battery divider and grip-current scaling.
//
// Rules from CLAUDE.md for the Mega: 8 KB SRAM (no dynamic allocation, small buffers), 5 V logic,
// Timer5 belongs to the Servo library, Timer0 to millis().
#include <Arduino.h>
#include <Wire.h>
#include <Servo.h>
#include <avr/wdt.h>
#include <math.h>
#include "SparkFun_BNO080_Arduino_Library.h"
#include "config.h"
#include "protocol.h"
#include "micolink.h"
#include "arm_ramp.h"

// Optional AVR hardware watchdog (recovers from a firmware lock-up). OFF by default: some Mega
// bootloaders do not clear the watchdog after a reset and then boot-loop. Enable only after checking yours.
#ifndef USE_HW_WDT
#define USE_HW_WDT 0
#endif

// ================= STATE =================
static float target_v = 0.0f;           // m/s, from 0x10
static float target_w = 0.0f;           // rad/s, from 0x10
static uint32_t last_cmd_ms = 0;        // time of the last valid 0x10 frame
static bool have_cmd = false;           // false until the first valid 0x10 arrives (motors stay at 0)
static bool estop_active = false;       // true while latched (pin or software); cleared only by an explicit 0x12 = 0
static bool sw_estop_request = false;   // set/cleared by 0x12 frames
static bool estop_clear_request = false;// a 0x12 = 0 arrived; applied in loop() once the pin is healthy
static uint32_t seq_counter = 0;

static Servo servo_joint[4];
static Servo servo_gripper;
static arm::Ramp arm_ramp;              // ramp + waypoint queue + position estimate (include/arm_ramp.h), ~150 B
static uint32_t last_link_ms = 0;       // last valid 0x10 or 0x11: the arm freezes when the Pi link is silent for 500 ms
static uint16_t grip_adc_raw = 0, grip_adc_zero = 0;
static bool grip_sensor_ok = false;

#if MICOLINK_ENABLE
static micolink::Parser flow_parser;      // ~75 bytes of SRAM, no allocation
static micolink::RangeSample flow_sample;
static uint32_t t_flow_fwd = 0;
#endif

#if IMU_ENABLE
static BNO080 imu;
static bool imu_ok = false;
#endif

// ================= FRAME TX =================
// Sends one frame only if the whole frame fits in the 64-byte TX ring, so the main loop (and with it the
// watchdog and E-stop checks) never blocks on the serial port. Returns false when skipped.
static bool sendFrame(uint8_t id, const void* payload, uint8_t len) {
    uint8_t buf[48];
    if (len > sizeof(buf) - 4) return false;
    if (Serial.availableForWrite() < len + 4) return false;
    uint8_t n = proto::build(buf, id, payload, len);
    Serial.write(buf, n);
    return true;
}

struct __attribute__((packed)) EncoderStatePacket { int32_t tick_delta[6]; uint32_t sequence; uint8_t estop_active; };
// 0x02 v2 (34 B): the first 21 bytes are the old layout (the bridge accepts both lengths). joint_angles = the Mega ESTIMATE (ramp state).
struct __attribute__((packed)) ArmFeedbackPacket  { float joint_angles[4]; uint8_t gripper_state; float current_amps;
                                                    uint16_t gripper_us; uint16_t grip_adc_raw; uint16_t grip_adc_zero;
                                                    uint8_t flags; uint8_t queue_pending; uint8_t waypoints_reached; uint32_t mega_ms; };
struct __attribute__((packed)) ImuPacket          { float q_w, q_x, q_y, q_z, gx, gy, gz, ax, ay, az; };
static_assert(sizeof(EncoderStatePacket) == 29, "0x01 payload must be 29 bytes");
static_assert(sizeof(ArmFeedbackPacket) == 34, "0x02 payload must be 34 bytes");
struct __attribute__((packed)) UltrasonicPacket   { uint16_t range_mm[5]; };
static_assert(sizeof(ImuPacket) == 40, "0x20 payload must be 40 bytes");
static_assert(sizeof(UltrasonicPacket) == 10, "0x05 payload must be 10 bytes");

// ================= MOTORS (20 kHz hardware PWM, Timer3 + Timer4) =================
static void motorsInit() {
    // Pins low first so the drivers see PWM low (= brake) while the timers are configured.
    const uint8_t pins[4] = {PIN_LEFT_PWM, PIN_LEFT_DIR, PIN_RIGHT_PWM, PIN_RIGHT_DIR};
    for (uint8_t i = 0; i < 4; i++) { pinMode(pins[i], OUTPUT); digitalWrite(pins[i], LOW); }
    digitalWrite(PIN_LEFT_DIR, LEFT_DIR_FORWARD_LEVEL);
    digitalWrite(PIN_RIGHT_DIR, RIGHT_DIR_FORWARD_LEVEL);
    // Mode 10: phase-correct PWM, TOP = ICRn; non-inverting on OCnA only (OCnB = pins 2/7 stay plain DIR outputs); clock = F_CPU.
    TCCR3A = _BV(COM3A1) | _BV(WGM31);
    TCCR3B = _BV(WGM33) | _BV(CS30);
    ICR3 = PWM_TOP; OCR3A = 0;
    TCCR4A = _BV(COM4A1) | _BV(WGM41);
    TCCR4B = _BV(WGM43) | _BV(CS40);
    ICR4 = PWM_TOP; OCR4A = 0;
}

// duty in [-1, 1]; positive = forward. Sign-magnitude: |duty| on PWM, sign on DIR. On a direction change the PWM is set to 0
// first, then DIR is switched, then the new duty is applied (the slew limit in loop() already ramps through zero).
static void setSide(volatile uint16_t* ocr, uint8_t dir_pin, uint8_t fwd_level, uint8_t* cur_dir, float duty) {
    uint16_t counts = (uint16_t)(fabsf(duty) * PWM_TOP + 0.5f);
    if (counts > PWM_TOP) counts = PWM_TOP;
    uint8_t want = (duty >= 0.0f) ? fwd_level : (fwd_level == LOW ? HIGH : LOW);
    noInterrupts();                               // 16-bit OCR writes go through the timer TEMP register
    if (counts == 0) { *ocr = 0; interrupts(); return; }   // PWM low = brake; keep DIR as it is
    if (want != *cur_dir) {
        *ocr = 0;
        digitalWrite(dir_pin, want);
        *cur_dir = want;
    }
    *ocr = counts;
    interrupts();
}

static uint8_t dir_l = LEFT_DIR_FORWARD_LEVEL, dir_r = RIGHT_DIR_FORWARD_LEVEL;
static void setMotors(float duty_left, float duty_right) {
    setSide(&OCR3A, PIN_LEFT_DIR, LEFT_DIR_FORWARD_LEVEL, &dir_l, duty_left);
    setSide(&OCR4A, PIN_RIGHT_DIR, RIGHT_DIR_FORWARD_LEVEL, &dir_r, duty_right);
}

static float duty_l = 0.0f, duty_r = 0.0f;       // slew-limited side duties (zeroed by every stop)
static void stopMotors() { duty_l = 0.0f; duty_r = 0.0f; setMotors(0.0f, 0.0f); }

// Both side duties from (v, w): open loop, nominal 12 V, no battery compensation (see config.h). When one side exceeds full duty
// BOTH are scaled by the same factor, so the turn radius v/w is kept (a per-side clamp bent the commanded curve).
static void sideDuties(float v, float w, float* dl, float* dr) {
    float l = (v - w * TRACK_WIDTH * 0.5f) / V_FULL_DUTY_M_S;
    float r = (v + w * TRACK_WIDTH * 0.5f) / V_FULL_DUTY_M_S;
    float m = fmaxf(fabsf(l), fabsf(r));
    if (m > 1.0f) { l /= m; r /= m; }
    *dl = l; *dr = r;
}

static float applyDeadband(float d) {
    if (MOTOR_MIN_DUTY <= 0.0f || fabsf(d) < 0.005f) return d;
    float a = MOTOR_MIN_DUTY + (1.0f - MOTOR_MIN_DUTY) * fabsf(d);
    return d > 0.0f ? a : -a;
}

// One ramp step toward target. Moving away from 0 (speeding up) uses MOTOR_ACCEL_SLEW_PER_S; moving toward 0 (slowing down,
// or the first half of a reversal) uses MOTOR_DECEL_SLEW_PER_S. Never overshoots the target.
static float slewToward(float cur, float target, float dt) {
    bool slowing = (cur > 0.0f && target < cur) || (cur < 0.0f && target > cur);
    float max_step = (slowing ? MOTOR_DECEL_SLEW_PER_S : MOTOR_ACCEL_SLEW_PER_S) * dt;
    if (slowing && fabsf(target - cur) > fabsf(cur) && max_step > fabsf(cur)) return 0.0f;   // reversal: stop at 0 first, speed up next pass
    if (target > cur + max_step) return cur + max_step;
    if (target < cur - max_step) return cur - max_step;
    return target;
}

// ================= ARM =================
// Pulse per joint from the ESTIMATE: zero pulse + direction * angle * 636.6 us/rad (180 deg servo over 500..2500 us), per-joint
// calibration in geometry_gen.h. (The old map scaled the elbow -2..2 rad = 229 deg onto the servo's 180 deg: the elbow turned 0.79x.)
static void armWriteServos() {
    for (uint8_t i = 0; i < (ARM_HAS_WRIST ? 4 : 3); i++)
        servo_joint[i].writeMicroseconds(arm::Ramp::pulse(arm_ramp.pos[i], ARM_SERVO_ZERO_US[i], ARM_SERVO_DIR[i], ARM_SERVO_US_PER_RAD,
                                                          SERVO_MIN_US, SERVO_MAX_US));
    servo_gripper.writeMicroseconds(arm_ramp.grip_us);
}

static void gripSensorCalibrate() {      // at boot, gripper idle: zero offset and presence of the current sensor
    uint32_t sum = 0;
    uint16_t lo = 1023, hi = 0;
    for (uint8_t i = 0; i < 64; i++) {
        uint16_t v = analogRead(PIN_GRIP_CURRENT_ADC);
        sum += v; if (v < lo) lo = v; if (v > hi) hi = v;
        delay(1);
    }
    grip_adc_zero = (uint16_t)(sum / 64);
    grip_sensor_ok = grip_adc_zero >= GRIP_ZERO_MIN_COUNTS && grip_adc_zero <= GRIP_ZERO_MAX_COUNTS && (hi - lo) <= GRIP_ZERO_MAX_SPREAD;
}

static float readGripAmps() {           // NaN without a sensor
    grip_adc_raw = analogRead(PIN_GRIP_CURRENT_ADC);
    if (!grip_sensor_ok) return NAN;
    return fabsf(((int16_t)grip_adc_raw - (int16_t)grip_adc_zero) * (5.0f / 1023.0f) / GRIP_SENSOR_V_PER_A);
}

static void armStep(uint16_t dt_ms) {
    float a = readGripAmps();
    int16_t ca = isnan(a) ? -1 : (int16_t)(a * 20.0f + 0.5f);
    arm_ramp.step(dt_ms, ca);
    armWriteServos();
}

// ================= FRAME RX =================
static bool finite(float x) { return !isnan(x) && !isinf(x); }

static void handleFrame(uint8_t id, uint8_t len, const uint8_t* p) {
    if (id == MSG_CMD_VEL && len == 8) {
        float v, w;
        memcpy(&v, p, 4);
        memcpy(&w, p + 4, 4);
        if (!finite(v) || !finite(w)) return;       // a corrupt-but-checksum-valid frame must not drive the motors
        target_v = v; target_w = w;
        last_cmd_ms = millis();
        last_link_ms = last_cmd_ms;
        have_cmd = true;
    } else if (id == MSG_ARM_CMD && len == 17) {
        float a[4];
        memcpy(a, p, 16);
        for (uint8_t i = 0; i < 4; i++) if (!finite(a[i])) return;
        last_link_ms = millis();
        if (estop_active) return;                   // arm is frozen while the E-stop is latched
        arm_ramp.command(a, p[16] != 0);            // a new pose = a waypoint; a repeat of the last pose is ignored
    } else if (id == MSG_ARM_CONFIG && len == 13) {
        arm_ramp.configure(p);                      // out-of-range values: the whole frame is ignored
    } else if (id == MSG_ESTOP_SW && len == 1) {
        if (p[0] == 1) { sw_estop_request = true; estop_clear_request = false; }
        else if (p[0] == 0) { estop_clear_request = true; }
    }
    // Any other id or length is dropped silently; the parser has already resynchronised.
}

// proto::Parser resynchronises on noise (drops one byte and rescans), so a good frame behind garbage or a stray 0xAA is never lost.
static void parseSerial() {
    static proto::Parser<24> parser;                // largest inbound payload is 17 bytes (0x11); 0x13 is 13
    while (Serial.available() > 0) {
        if (parser.feed((uint8_t)Serial.read())) handleFrame(parser.id(), parser.len(), parser.payload());
    }
}

#if ULTRASONIC_ENABLE
static const uint8_t US_TRIG_PINS[ULTRASONIC_COUNT] = {PIN_US_FL_TRIG, PIN_US_FR_TRIG, PIN_US_RL_TRIG, PIN_US_RR_TRIG, PIN_US_REAR_TRIG};
static const uint8_t US_ECHO_PINS[ULTRASONIC_COUNT] = {PIN_US_FL_ECHO, PIN_US_FR_ECHO, PIN_US_RL_ECHO, PIN_US_RR_ECHO, PIN_US_REAR_ECHO};
static uint16_t us_ranges_mm[ULTRASONIC_COUNT] = {0, 0, 0, 0, 0};

static void ultrasonicInit() {
    for (uint8_t i = 0; i < ULTRASONIC_COUNT; i++) {
        pinMode(US_TRIG_PINS[i], OUTPUT);
        digitalWrite(US_TRIG_PINS[i], LOW);
        pinMode(US_ECHO_PINS[i], INPUT);
    }
}

static uint16_t readUltrasonicMm(uint8_t idx) {
    digitalWrite(US_TRIG_PINS[idx], LOW);
    delayMicroseconds(2);
    digitalWrite(US_TRIG_PINS[idx], HIGH);
    delayMicroseconds(10);
    digitalWrite(US_TRIG_PINS[idx], LOW);
    unsigned long dur = pulseIn(US_ECHO_PINS[idx], HIGH, ULTRASONIC_ECHO_TIMEOUT_US);
    if (dur == 0UL) return 0;
    unsigned long mm = (dur * 343UL) / 2000UL;
    if (mm < ULTRASONIC_MIN_MM || mm > ULTRASONIC_MAX_MM) return 0;
    return (uint16_t)mm;
}
#endif

// ================= SENSORS / TELEMETRY =================
static float readBatteryVolts() {
    uint16_t sum = 0;
    for (uint8_t i = 0; i < 8; i++) sum += analogRead(PIN_BATTERY_ADC);   // average out ADC noise from the motor PWM
    return (sum / 8.0f / 1023.0f) * 5.0f * BATTERY_DIVIDER_RATIO;
}


#if IMU_ENABLE
static bool imuStart() {
    Wire.begin();
    Wire.setWireTimeout(25000, true);               // 25ms timeout: reset TWI hardware if bus hangs
    Wire.setClock(100000);                          // 100 kHz standard mode (more robust than 400kHz on jumper wires)
    const uint8_t addrs[2] = {BNO_ADDR_PRIMARY, BNO_ADDR_ALTERNATE};
    for (uint8_t i = 0; i < 2; i++) {
        if (imu.begin(addrs[i], Wire)) {
            Wire.setClock(100000);
            delay(50);
#if IMU_USE_GAME_ROTATION_VECTOR
            imu.enableGameRotationVector(20);       // 50 Hz, no magnetometer
#else
            imu.enableRotationVector(20);           // 50 Hz, full fusion
#endif
            delay(50);
            imu.enableGyro(20);
            delay(50);
            imu.enableAccelerometer(20);
            delay(50);
            return true;
        }
    }
    return false;
}
#endif

void setup() {
    motorsInit();
#if ULTRASONIC_ENABLE
    ultrasonicInit();
#endif                                    // motors off before anything else
    pinMode(PIN_ESTOP, INPUT_PULLUP);
    Serial.begin(115200);
#if MICOLINK_ENABLE
    Serial1.begin(MICOLINK_BAUD);                    // MTF-02P, 8N1 assumed (UNVERIFIED, see config.h)
#endif

    // 3-DOF arm: waist, shoulder, elbow (+ the gripper below). The wrist slot of 0x11 / 0x02 stays in the frame (fixed gripper mount
    // angle; no servo is attached, its estimate ramps like the others) so the UART layout keeps 4 joints.
    for (uint8_t i = 0; i < (ARM_HAS_WRIST ? 4 : 3); i++) servo_joint[i].attach(i == 0 ? PIN_SERVO_WAIST : i == 1 ? PIN_SERVO_SHOULDER :
                                                           i == 2 ? PIN_SERVO_ELBOW : PIN_SERVO_WRIST, SERVO_MIN_US, SERVO_MAX_US);
    servo_gripper.attach(PIN_SERVO_GRIPPER, SERVO_MIN_US, SERVO_MAX_US);
    arm::Config ac;
    for (uint8_t i = 0; i < 4; i++) ac.rate_mrad_s[i] = ARM_RAMP_MRAD_S[i];
    ac.grip_rate_us_s = GRIP_RATE_US_S; ac.grip_backoff_us = GRIP_BACKOFF_US; ac.grip_stall_ca = GRIP_STALL_CA; ac.grip_dwell_10ms = GRIP_DWELL_10MS;
    arm_ramp.init(ARM_STOW_Q4, ARM_JOINT_MIN_Q4, ARM_JOINT_MAX_Q4, ac, GRIP_OPEN_US, GRIP_CLOSE_US);   // powers up at the stow pose, gripper closed
    armWriteServos();
    gripSensorCalibrate();

#if IMU_ENABLE
    imu_ok = imuStart();                             // if false: no 0x20 frames are sent, the Pi sees the IMU missing
#endif

    uint32_t now = millis();
    last_cmd_ms = now;
    last_link_ms = now;
#if USE_HW_WDT
    wdt_enable(WDTO_250MS);
#endif
}

void loop() {
    static uint32_t t_arm = 0, t_enc = 0, t_imu = 0, t_fb = 0, t_batt = 0, t_estop_ok = 0;
    static uint32_t imu_last_ms = 0;
    static bool imu_have_data = false;
#if USE_HW_WDT
    wdt_reset();
#endif

    parseSerial();
    uint32_t now = millis();                         // read AFTER parsing: handleFrame() stamps are then never newer than now

    // 0. MTF-02P: drain Serial1 every pass (the AVR RX ring is 64 bytes: never skip this),
    //    forward the latest msg 0x51 to the Pi as 0x04 at most every MICOLINK_FWD_MIN_MS. Skipped frames are not queued.
#if MICOLINK_ENABLE
    while (Serial1.available() > 0) {
        if (flow_parser.feed((uint8_t)Serial1.read()) && flow_parser.msgId() == micolink::MSG_RANGE_SENSOR &&
            flow_parser.len() == micolink::RANGE_PAYLOAD_LEN) {
            micolink::decodeRange(flow_parser.payload(), &flow_sample);
            if ((uint32_t)(millis() - t_flow_fwd) >= MICOLINK_FWD_MIN_MS) {
                micolink::FlowPacket fp;
                micolink::toPacket(flow_sample, &fp);
                if (sendFrame(MSG_FLOW, &fp, sizeof(fp))) t_flow_fwd = millis();
            }
        }
    }
#endif

    // 1. E-stop LATCH. Pin open (NC switch pressed or wire cut) or a software request latches it; it stays latched when the pin
    //    is released. It clears only on an explicit 0x12 = 0 frame, and only while the pin has read healthy for the debounce time.
    bool pin_active = ESTOP_PIN_ENABLED && (digitalRead(PIN_ESTOP) == ESTOP_ACTIVE_LEVEL);   // ESTOP_PIN_ENABLED 0 = pin ignored (config.h)
    if (pin_active) t_estop_ok = now;
    bool pin_healthy = !pin_active && (uint32_t)(now - t_estop_ok) >= ESTOP_RELEASE_DEBOUNCE_MS;
    if (pin_active || sw_estop_request) estop_active = true;
    if (estop_clear_request) {
        if (pin_healthy) { estop_active = false; sw_estop_request = false; }
        estop_clear_request = false;                 // a refused clear is dropped (the clear is consumed here each loop, so a 0 that arrived before a press cannot linger); the operator must send a new True->False edge
    }
    if (estop_active) {
        target_v = 0.0f; target_w = 0.0f; have_cmd = false;   // command forgotten: a new 0x10 is needed after the clear
    }

    // 2. 500 ms command watchdog on 0x10, and no motion before the first valid command.
    bool cmd_fresh = have_cmd && (uint32_t)(now - last_cmd_ms) <= WATCHDOG_TIMEOUT_MS;
    static uint32_t t_motor = 0;
    float dt_m = (float)(uint32_t)(now - t_motor) * 0.001f;
    t_motor = now;
    if (dt_m > 0.05f) dt_m = 0.05f;                  // a long pass (IMU re-init) must not allow a big jump
    if (estop_active || !cmd_fresh) {
        stopMotors();                                // stops are immediate, never slew limited
    } else {
        float tl, tr;
        sideDuties(target_v, target_w, &tl, &tr);
        duty_l = slewToward(duty_l, tl, dt_m);
        duty_r = slewToward(duty_r, tr, dt_m);
        setMotors(applyDeadband(duty_l), applyDeadband(duty_r));
    }

    // 3. Arm: frozen at the current estimate (servos hold it, the gripper keeps its state) on E-stop or when neither 0x10 nor 0x11 arrived
    //    for 500 ms (Pi link lost; the bridge repeats the last 0x11 at 5 Hz). The ramp uses the MEASURED dt: the ultrasonic pulseIn() can
    //    stall a pass by up to 15 ms, the carried remainder keeps the average rate exact (the estimate is the ramp, so it stays exact).
    bool link_stale = (uint32_t)(now - last_link_ms) > WATCHDOG_TIMEOUT_MS;
    arm_ramp.setFrozen(estop_active || link_stale);
    if ((uint32_t)(now - t_arm) >= ARM_STEP_MS) { armStep((uint16_t)(now - t_arm)); t_arm = now; }

#if IMU_ENABLE      // the BNO085 is on the Pi I2C (2026-12-15): the Mega does not touch it and sends no 0x20 frames
    // 4. IMU: drain sensor hub reports every pass, send the latest sample at 100 Hz.
    //    Samples older than IMU_STALE_MS (hub hung, I2C broken) are NOT resent: 0x20 frames stop and the Pi sees the loss.
    if (imu_ok) {
        while (imu.dataAvailable()) {
            imu_have_data = true;
            imu_last_ms = now;
        }
    }
    // 4a. IMU recovery: no report for IMU_REINIT_MS, an I2C timeout, or no IMU found at boot -> restart the bus and the
    //     BNO085, at most once per IMU_REINIT_PERIOD_MS. imuStart() blocks for some 100 ms: motors are stopped first (the
    //     next valid 0x10 restarts them), the servos keep their pulses (interrupt driven).
    static uint32_t imu_ok_since = 0, t_reinit = 0;
    if (imu_ok && !imu_have_data && imu_ok_since == 0) imu_ok_since = now;
    uint32_t imu_silent_ms = imu_have_data ? (uint32_t)(now - imu_last_ms) : (imu_ok ? (uint32_t)(now - imu_ok_since) : IMU_REINIT_MS + 1);
    bool i2c_timeout = Wire.getWireTimeoutFlag();
    if ((imu_silent_ms > IMU_REINIT_MS || i2c_timeout) && (uint32_t)(now - t_reinit) >= IMU_REINIT_PERIOD_MS) {
        t_reinit = now;
        stopMotors();
#if USE_HW_WDT
        wdt_disable();
#endif
        Wire.clearWireTimeoutFlag();
        imu_ok = imuStart();
        imu_have_data = false;
        now = millis();
        imu_ok_since = now;
        t_reinit = now;
#if USE_HW_WDT
        wdt_enable(WDTO_250MS);
#endif
    }
    bool imu_fresh = imu_have_data && (uint32_t)(now - imu_last_ms) <= IMU_STALE_MS;
    if (imu_ok && imu_fresh && (uint32_t)(now - t_imu) >= 10) {
        ImuPacket p = { imu.getQuatReal(), imu.getQuatI(), imu.getQuatJ(), imu.getQuatK(),
                        imu.getGyroX(), imu.getGyroY(), imu.getGyroZ(),
                        imu.getAccelX(), imu.getAccelY(), imu.getAccelZ() };
        if (sendFrame(MSG_IMU_DATA, &p, sizeof(p))) t_imu = now;
    }
#else
    (void)t_imu; (void)imu_last_ms; (void)imu_have_data;
#endif

    // 5. EncoderState at 50 Hz. No encoders on the Mega: ticks are 0; sequence and E-stop are the content.
    if ((uint32_t)(now - t_enc) >= 20) {
        EncoderStatePacket p;
        memset(&p, 0, sizeof(p));
        p.sequence = seq_counter;
        p.estop_active = estop_active ? 1 : 0;
        if (sendFrame(MSG_ENCODER_STATE, &p, sizeof(p))) { t_enc = now; seq_counter++; }
    }

    // 6. ArmFeedback (v2, 34 B) at 20 Hz: the ESTIMATE (ramp state), not the command.
    if ((uint32_t)(now - t_fb) >= ARM_FEEDBACK_MS) {
        ArmFeedbackPacket p;
        for (uint8_t i = 0; i < 4; i++) p.joint_angles[i] = arm_ramp.pos[i] * 1e-4f;
        p.gripper_state = arm_ramp.gripClosedState() ? 1 : 0;
        p.current_amps = grip_sensor_ok ? fabsf(((int16_t)grip_adc_raw - (int16_t)grip_adc_zero) * (5.0f / 1023.0f) / GRIP_SENSOR_V_PER_A) : NAN;
        p.gripper_us = (uint16_t)arm_ramp.grip_us;
        p.grip_adc_raw = grip_adc_raw; p.grip_adc_zero = grip_adc_zero;
        p.flags = (arm_ramp.moving() ? arm::F_MOVING : 0) | (link_stale ? arm::F_FROZEN_LINK : 0) | (estop_active ? arm::F_FROZEN_ESTOP : 0)
                | (arm_ramp.grip_contact ? arm::F_GRIP_CONTACT : 0) | (arm_ramp.gripClosedState() ? arm::F_GRIP_HELD : 0)
                | (grip_sensor_ok ? arm::F_CURRENT_VALID : 0) | (arm_ramp.overflow ? arm::F_QUEUE_OVERFLOW : 0) | (arm_ramp.config_rx ? arm::F_CONFIG_RX : 0);
        p.queue_pending = arm_ramp.pending();
        p.waypoints_reached = arm_ramp.wp_seq;
        p.mega_ms = now;
        if (sendFrame(MSG_ARM_FEEDBACK, &p, sizeof(p))) t_fb = now;
    }

    // 7. BatteryVoltage at 5 Hz.
    if ((uint32_t)(now - t_batt) >= 200) {
        float volts = readBatteryVolts();
        if (sendFrame(MSG_BATTERY, &volts, sizeof(volts))) t_batt = now;
    }
#if ULTRASONIC_ENABLE
    // 8. Ultrasonic sensors: round-robin 1 sensor every ULTRASONIC_PERIOD_MS (33 ms) -> ~6 Hz frame 0x05.
    static uint32_t t_us = 0;
    static uint8_t us_idx = 0;
    if ((uint32_t)(now - t_us) >= ULTRASONIC_PERIOD_MS) {
        t_us = now;
        us_ranges_mm[us_idx] = readUltrasonicMm(us_idx);
        us_idx++;
        if (us_idx >= ULTRASONIC_COUNT) {
            us_idx = 0;
            UltrasonicPacket up;
            for (uint8_t i = 0; i < ULTRASONIC_COUNT; i++) up.range_mm[i] = us_ranges_mm[i];
            sendFrame(MSG_ULTRASONIC, &up, sizeof(up));
        }
    }
#endif
}
