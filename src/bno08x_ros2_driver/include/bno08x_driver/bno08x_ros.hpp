#pragma once

#include <mutex>
#include <chrono>
#include <functional>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/magnetic_field.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include "bno08x_driver/bno08x.hpp"
#include "bno08x_driver/logger.h"
#include "bno08x_driver/watchdog.hpp"
#include "sh2/sh2.h"

class BNO08xROS : public rclcpp::Node
{
public:
    BNO08xROS();
    ~BNO08xROS();
    void sensor_callback(void *cookie, sh2_SensorValue_t *sensor_value);

private:
    void init_comms();
    void init_parameters();
    void init_sensor();
    void poll_timer_callback();
    void reset();

    // ROS Publishers
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_publisher_;
    rclcpp::Publisher<sensor_msgs::msg::MagneticField>::SharedPtr mag_publisher_;
    sensor_msgs::msg::Imu imu_msg_;
    sensor_msgs::msg::MagneticField mag_msg_;
    uint8_t imu_received_flag_;

    // ROS Timer
    rclcpp::TimerBase::SharedPtr poll_timer_;

    // BNO08X Sensor Interface
    BNO08x* bno08x_;
    std::mutex bno08x_mutex_;
    CommInterface* comm_interface_;

    // Watchdog
    Watchdog* watchdog_;

    // Parameters
    std::string frame_id_;
    std::string imu_topic_;
    bool publish_magnetic_field_;
    int magnetic_field_rate_;
    bool publish_imu_;
    bool use_game_rv_ = true;   // true = SH2 game rotation vector (no magnetometer), false = rotation vector
    int imu_rate_;
    // IGVC: board mounting (body <- sensor), rad. The published /imu/data is rotated into the rover body frame (REP 103),
    // so consumers that read the quaternion directly get body roll / pitch / yaw. Chip facing DOWN = mount_roll pi.
    double mount_roll_ = 0.0, mount_pitch_ = 0.0, mount_yaw_ = 0.0;
    double qm_w_ = 1.0, qm_x_ = 0.0, qm_y_ = 0.0, qm_z_ = 0.0;   // quaternion of the mount rotation
    double rm_[3][3] = {{1,0,0},{0,1,0},{0,0,1}};                // its rotation matrix
    void apply_mount();

    bool publish_orientation_;
    bool publish_acceleration_;
    bool publish_angular_velocity_;
};

