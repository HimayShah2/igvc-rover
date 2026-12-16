#include <cmath>
#include "bno08x_driver/bno08x_ros.hpp"
#include "bno08x_driver/i2c_interface.hpp"
#include "bno08x_driver/uart_interface.hpp"
#include "bno08x_driver/spi_interface.hpp"

constexpr uint8_t ROTATION_VECTOR_RECEIVED = 0x01;
constexpr uint8_t ACCELEROMETER_RECEIVED   = 0x02;
constexpr uint8_t GYROSCOPE_RECEIVED       = 0x04;

BNO08xROS::BNO08xROS()
    : Node("bno08x_driver")
{  
    this->init_parameters();
    this->init_comms();
    this->init_sensor();

    if (publish_imu_) {
        this->imu_publisher_ = this->create_publisher<sensor_msgs::msg::Imu>(imu_topic_, 10);
        RCLCPP_INFO(this->get_logger(), "IMU Publisher created on topic: %s", imu_topic_.c_str());
        RCLCPP_INFO(this->get_logger(), "IMU Rate: %d", imu_rate_);
    }

    if (publish_magnetic_field_) {
        mag_publisher_ = this->create_publisher<sensor_msgs::msg::MagneticField>(
                                                                        "/magnetic_field", 10);
        RCLCPP_INFO(this->get_logger(), "Magnetic Field Publisher created");
        RCLCPP_INFO(this->get_logger(), "Magnetic Field Rate: %d", magnetic_field_rate_);
    }

    // Poll the sensor at the rate of the fastest sensor
    this->imu_received_flag_ = 0;
    if(this->imu_rate_ < this->magnetic_field_rate_){
        this->poll_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1000/this->magnetic_field_rate_), // Hz to ms
            std::bind(&BNO08xROS::poll_timer_callback, this)
        );
    } else {
        this->poll_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(1000/this->imu_rate_), // Hz to ms
            std::bind(&BNO08xROS::poll_timer_callback, this)
        );
    }

    // Initialize the watchdog timer
    auto timeout = std::chrono::milliseconds(2000);
    watchdog_ = new Watchdog();
    watchdog_->set_timeout(timeout);
    watchdog_->set_check_interval(timeout / 2); 
    watchdog_->set_callback([this]() {
        RCLCPP_ERROR(this->get_logger(), "Watchdog timeout! No data received from sensor. Resetting...");
        this->reset();
    });
    watchdog_->start();

    RCLCPP_INFO(this->get_logger(), "BNO08X ROS Node started.");
}

BNO08xROS::~BNO08xROS() {
    delete watchdog_;
    delete bno08x_;
    delete comm_interface_;
}

/**
 * @brief Initialize the communication interface
 * 
 * communication interface based on the parameters
 */
void BNO08xROS::init_comms() {
    bool i2c_enabled, uart_enabled, spi_enabled;
    this->get_parameter("i2c.enabled", i2c_enabled);
    this->get_parameter("uart.enabled", uart_enabled);
    this->get_parameter("spi.enabled", spi_enabled);

    if (i2c_enabled) {
        std::string device;
        std::string address;
        this->get_parameter("i2c.bus", device);
        this->get_parameter("i2c.address", address);
        RCLCPP_INFO(this->get_logger(), "Communication Interface: I2C");
        try {
            comm_interface_ = new I2CInterface(device, std::stoi(address, nullptr, 16));
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), 
                    "Failed to create I2CInterface: %s", e.what());
            throw std::runtime_error("I2CInterface creation failed");
        }
    } else if (uart_enabled) {
        RCLCPP_INFO(this->get_logger(), "Communication Interface: UART");
        std::string device;
        this->get_parameter("uart.device", device);
        try{
            comm_interface_ = new UARTInterface(device);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), 
                    "UART Interface not implemented: %s", e.what());
            throw std::runtime_error("UARTInterface creation failed");
        }
    } else if (spi_enabled){
        RCLCPP_INFO(this->get_logger(), "Communication Interface: SPI");
        std::string device;
        this->get_parameter("spi.device", device);
        try {
            comm_interface_ = new SPIInterface(device);
        } catch (const std::exception& e) {
            RCLCPP_ERROR(this->get_logger(), 
                    "SPI Interface not implemented: %s", e.what());
            throw std::runtime_error("SPIInterface creation failed");
        }
    } else {
        RCLCPP_ERROR(this->get_logger(), "No communication interface enabled!");
        throw std::runtime_error("Communication interface setup failed");
    }
}

/**
 * @brief Initialize the parameters
 * 
 * This function initializes the parameters for the node
 * 
 */
void BNO08xROS::init_parameters() {
    this->declare_parameter<std::string>("frame_id", "imu_link");
    this->declare_parameter<std::string>("imu_topic", "/imu/data");

    this->declare_parameter<bool>("publish.magnetic_field.enabled", true);
    this->declare_parameter<int>("publish.magnetic_field.rate", 100);
    this->declare_parameter<bool>("publish.imu.enabled", true);
    this->declare_parameter<int>("publish.imu.rate", 100);
    this->declare_parameter<double>("mount_roll", 0.0);    // IGVC: board mounting, rad (chip facing down = pi)
    this->declare_parameter<double>("mount_pitch", 0.0);
    this->declare_parameter<double>("mount_yaw", 0.0);
    this->declare_parameter<bool>("game_rotation_vector", false);  // IGVC owner 2026-12-15: false = Rotation Vector with magnetometer; true = no magnetometer

    this->declare_parameter<bool>("i2c.enabled", true);
    this->declare_parameter<std::string>("i2c.bus", "/dev/i2c-1");
    this->declare_parameter<std::string>("i2c.address", "0x4A");
    this->declare_parameter<bool>("uart.enabled", false);
    this->declare_parameter<std::string>("uart.device", "/dev/ttyACM0");
    this->declare_parameter<bool>("spi.enabled", false);
    this->declare_parameter<std::string>("spi.device", "/dev/spidev0.0");

    this->get_parameter("frame_id", frame_id_);
    this->get_parameter("imu_topic", imu_topic_);

    this->get_parameter("publish.magnetic_field.enabled", publish_magnetic_field_);
    this->get_parameter("publish.magnetic_field.rate", magnetic_field_rate_);
    this->get_parameter("publish.imu.enabled", publish_imu_);
    this->get_parameter("publish.imu.rate", imu_rate_);
    this->get_parameter("game_rotation_vector", use_game_rv_);
    this->get_parameter("mount_roll", mount_roll_);
    this->get_parameter("mount_pitch", mount_pitch_);
    this->get_parameter("mount_yaw", mount_yaw_);
    {   // quaternion and matrix of R = Rz(yaw) Ry(pitch) Rx(roll), body <- sensor
        const double cr = std::cos(mount_roll_ / 2), sr = std::sin(mount_roll_ / 2);
        const double cp = std::cos(mount_pitch_ / 2), sp = std::sin(mount_pitch_ / 2);
        const double cy = std::cos(mount_yaw_ / 2), sy = std::sin(mount_yaw_ / 2);
        qm_w_ = cr * cp * cy + sr * sp * sy;
        qm_x_ = sr * cp * cy - cr * sp * sy;
        qm_y_ = cr * sp * cy + sr * cp * sy;
        qm_z_ = cr * cp * sy - sr * sp * cy;
        const double w = qm_w_, x = qm_x_, y = qm_y_, z = qm_z_;
        rm_[0][0] = 1 - 2 * (y * y + z * z); rm_[0][1] = 2 * (x * y - w * z);     rm_[0][2] = 2 * (x * z + w * y);
        rm_[1][0] = 2 * (x * y + w * z);     rm_[1][1] = 1 - 2 * (x * x + z * z); rm_[1][2] = 2 * (y * z - w * x);
        rm_[2][0] = 2 * (x * z - w * y);     rm_[2][1] = 2 * (y * z + w * x);     rm_[2][2] = 1 - 2 * (x * x + y * y);
        RCLCPP_INFO(this->get_logger(), "IMU mount roll %.3f pitch %.3f yaw %.3f rad (body <- sensor)", mount_roll_, mount_pitch_, mount_yaw_);
    }
}

/**
 * @brief IGVC: rotate the assembled IMU message from the sensor frame into the rover body frame.
 * Vectors: v_body = R v_sensor. Orientation: q_world_body = q_world_sensor * conj(q_mount).
 */
void BNO08xROS::apply_mount() {
    if (mount_roll_ == 0.0 && mount_pitch_ == 0.0 && mount_yaw_ == 0.0) return;
    auto rot = [this](double &a, double &b, double &c) {
        const double x = a, y = b, z = c;
        a = rm_[0][0] * x + rm_[0][1] * y + rm_[0][2] * z;
        b = rm_[1][0] * x + rm_[1][1] * y + rm_[1][2] * z;
        c = rm_[2][0] * x + rm_[2][1] * y + rm_[2][2] * z;
    };
    auto &av = imu_msg_.angular_velocity; rot(av.x, av.y, av.z);
    auto &la = imu_msg_.linear_acceleration; rot(la.x, la.y, la.z);
    auto &q = imu_msg_.orientation;
    const double w1 = q.w, x1 = q.x, y1 = q.y, z1 = q.z;
    const double w2 = qm_w_, x2 = -qm_x_, y2 = -qm_y_, z2 = -qm_z_;   // conj(q_mount)
    q.w = w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2;
    q.x = w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2;
    q.y = w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2;
    q.z = w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2;
}

/**
 * @brief Initialize the sensor
 * 
 * This function initializes the sensor and enables the required sensor reports
 * 
 */
void BNO08xROS::init_sensor() {

    try {
        bno08x_ = new BNO08x(comm_interface_, std::bind(&BNO08xROS::sensor_callback, this, 
                                        std::placeholders::_1, std::placeholders::_2), this);
    } catch (const std::bad_alloc& e) {
        RCLCPP_ERROR(this->get_logger(), 
                        "Failed to allocate memory for BNO08x object: %s", e.what());
        throw std::runtime_error("BNO08x object allocation failed");
    }

    if (!bno08x_->begin()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to initialize BNO08X sensor");
        throw std::runtime_error("BNO08x initialization failed");
    }

    if (publish_magnetic_field_) {
        if(!this->bno08x_->enable_report(SH2_MAGNETIC_FIELD_CALIBRATED, 
                                         1000000/this->magnetic_field_rate_)){   // Hz to us
            RCLCPP_ERROR(this->get_logger(), "Failed to enable magnetic field sensor");
        }
    }
    if (publish_imu_) {
        if(!this->bno08x_->enable_report(use_game_rv_ ? SH2_GAME_ROTATION_VECTOR : SH2_ROTATION_VECTOR, 
                                         1000000/this->imu_rate_)){              // Hz to us
            RCLCPP_ERROR(this->get_logger(), "Failed to enable rotation vector sensor");
        }
        if(!this->bno08x_->enable_report(SH2_ACCELEROMETER,
                                         1000000/this->imu_rate_)){              // Hz to us
            RCLCPP_ERROR(this->get_logger(), "Failed to enable accelerometer sensor");
        }
        if(!this->bno08x_->enable_report(SH2_GYROSCOPE_CALIBRATED, 
                                         1000000/this->imu_rate_)){              // Hz to us
            RCLCPP_ERROR(this->get_logger(), "Failed to enable gyroscope sensor");
        }
    }
    if (!(publish_imu_ || publish_magnetic_field_)) {
        RCLCPP_ERROR(this->get_logger(), "No sensor reports enabled! Exiting...");
        throw std::runtime_error("No sensor reports enabled");
    }
}   

/**
 * @brief Callback function for sensor events
 * 
 * @param cookie Pointer to the object that called the function, not used here
 * @param sensor_value The sensor value from parsing the sensor event buffer
 * 
 */
void BNO08xROS::sensor_callback(void *cookie, sh2_SensorValue_t *sensor_value) {
	DEBUG_LOG("Sensor Callback");
    watchdog_->reset();
	switch(sensor_value->sensorId){
		case SH2_MAGNETIC_FIELD_CALIBRATED:
			this->mag_msg_.magnetic_field.x = sensor_value->un.magneticField.x;
			this->mag_msg_.magnetic_field.y = sensor_value->un.magneticField.y;
			this->mag_msg_.magnetic_field.z = sensor_value->un.magneticField.z;
			this->mag_msg_.magnetic_field_covariance[0] = 1e-6;
			this->mag_msg_.magnetic_field_covariance[4] = 1e-6;
			this->mag_msg_.magnetic_field_covariance[8] = 1e-6;
			this->mag_msg_.header.frame_id = this->frame_id_;
			this->mag_msg_.header.stamp = this->get_clock()->now();
			// IMU will still return infrequent magnetic field reports even if the report
			// was not enabled, so check it was enabled before publishing.
			if (publish_magnetic_field_) {
				this->mag_publisher_->publish(this->mag_msg_);
			}
			break;
		case SH2_GAME_ROTATION_VECTOR:
		case SH2_ROTATION_VECTOR: {
			const bool game = (sensor_value->sensorId == SH2_GAME_ROTATION_VECTOR);   // game RV: no magnetometer, no accuracy estimate
			this->imu_msg_.orientation.x = game ? sensor_value->un.gameRotationVector.i : sensor_value->un.rotationVector.i;
			this->imu_msg_.orientation.y = game ? sensor_value->un.gameRotationVector.j : sensor_value->un.rotationVector.j;
			this->imu_msg_.orientation.z = game ? sensor_value->un.gameRotationVector.k : sensor_value->un.rotationVector.k;
			this->imu_msg_.orientation.w = game ? sensor_value->un.gameRotationVector.real : sensor_value->un.rotationVector.real;
			float rad_accuracy = game ? 0.0f : sensor_value->un.rotationVector.accuracy;
			double orient_var = (rad_accuracy > 0.0f) ? static_cast<double>(rad_accuracy * rad_accuracy) : 0.0025;
			this->imu_msg_.orientation_covariance[0] = orient_var;
			this->imu_msg_.orientation_covariance[4] = orient_var;
			this->imu_msg_.orientation_covariance[8] = orient_var;
			imu_received_flag_ |= ROTATION_VECTOR_RECEIVED;
			break;
		}
		case SH2_ACCELEROMETER:
			this->imu_msg_.linear_acceleration.x = sensor_value->un.accelerometer.x;
			this->imu_msg_.linear_acceleration.y = sensor_value->un.accelerometer.y;
			this->imu_msg_.linear_acceleration.z = sensor_value->un.accelerometer.z;
			this->imu_msg_.linear_acceleration_covariance[0] = 0.01;
			this->imu_msg_.linear_acceleration_covariance[4] = 0.01;
			this->imu_msg_.linear_acceleration_covariance[8] = 0.01;
			imu_received_flag_ |= ACCELEROMETER_RECEIVED;
			break;
		case SH2_GYROSCOPE_CALIBRATED:
			this->imu_msg_.angular_velocity.x = sensor_value->un.gyroscope.x;
			this->imu_msg_.angular_velocity.y = sensor_value->un.gyroscope.y;
			this->imu_msg_.angular_velocity.z = sensor_value->un.gyroscope.z;
			this->imu_msg_.angular_velocity_covariance[0] = 0.0001;
			this->imu_msg_.angular_velocity_covariance[4] = 0.0001;
			this->imu_msg_.angular_velocity_covariance[8] = 0.0001;
			imu_received_flag_ |= GYROSCOPE_RECEIVED;
			break;
		default:
			break;
	}

	if(imu_received_flag_ == (ROTATION_VECTOR_RECEIVED | ACCELEROMETER_RECEIVED | GYROSCOPE_RECEIVED)){
		this->imu_msg_.header.frame_id = this->frame_id_;
		this->imu_msg_.header.stamp = this->get_clock()->now();
		apply_mount();
		this->imu_publisher_->publish(this->imu_msg_);
		imu_received_flag_ = 0;
	}

}

/**
 * @brief Poll the sensor for new events
 * 
 * This function is called periodically at the rate of the fastest sensor report
 * to get the buffered sensor events
 * called by the poll_timer_ timer
 */
void BNO08xROS::poll_timer_callback() {
    {
        std::lock_guard<std::mutex> lock(bno08x_mutex_);
        this->bno08x_->poll();
    }
}

void BNO08xROS::reset() {
    std::lock_guard<std::mutex> lock(bno08x_mutex_);
    delete bno08x_;
    this->init_sensor();
}
