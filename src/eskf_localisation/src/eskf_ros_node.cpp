#include "eskf_localisation/eskf_ros_node.hpp"

EskfNode::EskfNode() : Node("eskf_node")
{
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
        "/livox/imu", 10,
        std::bind(&EskfNode::imuCallback, this, std::placeholders::_1));

    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/vector_robot_controller/odom", 10,
        std::bind(&EskfNode::odomCallback, this, std::placeholders::_1));

    // Create publisher
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
        "/eskf/odometry", 10);

    RCLCPP_INFO(this->get_logger(), "ESKF node initialized.");
}

void EskfNode::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    double gx = msg->angular_velocity.x;
    double gy = msg->angular_velocity.y;
    double gz = msg->angular_velocity.z;

    double ax = msg->linear_acceleration.x;
    double ay = msg->linear_acceleration.y;
    double az = msg->linear_acceleration.z;

    RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,
        "IMU: gyro [%.3f %.3f %.3f], accel [%.3f %.3f %.3f]",
        gx, gy, gz, ax, ay, az
    );
}

void EskfNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    double px = msg->pose.pose.position.x;
    double py = msg->pose.pose.position.y;

    double vx = msg->twist.twist.linear.x;

    RCLCPP_INFO_THROTTLE(
        this->get_logger(),
        *this->get_clock(),
        1000,
        "Odom: pos [%.3f %.3f], vel [%.3f]",
        px, py, vx
    );

    nav_msgs::msg::Odometry out_msg = *msg;

    out_msg.header.frame_id = "odom";
    out_msg.child_frame_id = "base_link";

    odom_pub_->publish(out_msg);
}
