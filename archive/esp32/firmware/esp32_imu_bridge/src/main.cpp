#include <Arduino.h>
#include <Wire.h>
#include "SparkFun_BNO080_Arduino_Library.h"

BNO080 myIMU;

#define PROTOCOL_START_BYTE 0xAA
#define MSG_IMU_DATA        0x20
#ifndef IMU_USE_GAME_ROTATION_VECTOR
#define IMU_USE_GAME_ROTATION_VECTOR 1  // Default 1: gyro+accel only (avoids motor/steel mag interference; ~0.5 deg/min drift)
#endif

void setup() {
    Serial.begin(115200);
    Wire.begin(21, 22);  // SDA=21, SCL=22

    if (myIMU.begin() == false) {
        // IMU Init Failed
    }
    Wire.setClock(400000); // 400kHz I2C
#if IMU_USE_GAME_ROTATION_VECTOR
    myIMU.enableGameRotationVector(10); // 10ms = 100 Hz (no magnetometer)
#else
    myIMU.enableRotationVector(10);     // 10ms = 100 Hz (9-DOF magnetometer fusion)
#endif
    myIMU.enableGyro(10);
    myIMU.enableAccelerometer(10);
}

void loop() {
    if (myIMU.dataAvailable()) {
        float qx = myIMU.getQuatI();
        float qy = myIMU.getQuatJ();
        float qz = myIMU.getQuatK();
        float qw = myIMU.getQuatReal();

        float gx = myIMU.getGyroX();
        float gy = myIMU.getGyroY();
        float gz = myIMU.getGyroZ();

        float ax = myIMU.getAccelX();
        float ay = myIMU.getAccelY();
        float az = myIMU.getAccelZ();

        uint8_t payload[40];
        float floats[10] = {qw, qx, qy, qz, gx, gy, gz, ax, ay, az};
        memcpy(payload, floats, 40);

        uint8_t cs = MSG_IMU_DATA ^ 40;
        for (int i = 0; i < 40; i++) cs ^= payload[i];

        Serial.write(PROTOCOL_START_BYTE);
        Serial.write(MSG_IMU_DATA);
        Serial.write(40);
        Serial.write(payload, 40);
        Serial.write(cs);
    }
}
