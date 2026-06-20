#ifndef ESKF_ROS_NODE_HPP
#define ESKF_ROS_NODE_HPP

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <nav_msgs/msg/odometry.hpp>

extern "C"
{
#include "eskf_localisation/eskf_core.h"
}

class EskfRosNode : public rclcpp::Node
{
public:
    EskfRosNode();

private:
    void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg);
    void rtkCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
    void publishEskfOdometry(const rclcpp::Time &stamp);
    void publishTimerCallback();

    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr rtk_sub_;

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr eskf_odom_pub_;
    rclcpp::TimerBase::SharedPtr publish_timer_;

    EskfFilter filter_;

    rclcpp::Time last_imu_time_;
    bool has_last_imu_time_;

    bool filter_initialized_from_odom_;
};

#endif