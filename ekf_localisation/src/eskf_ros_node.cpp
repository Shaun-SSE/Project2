#include "eskf_localisation/eskf_ros_node.hpp"
#include <functional>
#include <chrono>

EskfRosNode::EskfRosNode()
: Node("eskf_ros_node"),
  has_last_imu_time_(false),
  filter_initialized_from_odom_(false)
{
    eskf_init(&filter_);

    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>("/livox/imu", 10, std::bind(&EskfRosNode::imuCallback, this, std::placeholders::_1));
    rtk_sub_ = this->create_subscription<nav_msgs::msg::Odometry>("/fixposition/odometry_enu", rclcpp::SensorDataQoS(), std::bind(&EskfRosNode::rtkCallback, this, std::placeholders::_1));
    eskf_odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/eskf/odometry", 10);
    publish_timer_ = this->create_wall_timer(std::chrono::milliseconds(100), std::bind(&EskfRosNode::publishTimerCallback, this));
}

void EskfRosNode::imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg)
{
    rclcpp::Time current_time = msg->header.stamp;

    if (!has_last_imu_time_)
    {
        last_imu_time_ = current_time;
        has_last_imu_time_ = true;
        return;
    }

    double dt = (current_time - last_imu_time_).seconds();
    last_imu_time_ = current_time;

    EskfInput input;

    input.u[0] = msg->angular_velocity.x;
    input.u[1] = msg->angular_velocity.y;
    input.u[2] = msg->angular_velocity.z;

    input.u[3] = msg->linear_acceleration.x;
    input.u[4] = msg->linear_acceleration.y;
    input.u[5] = msg->linear_acceleration.z;

    eskf_compute_process_jacobians(&filter_, &input, dt);
    eskf_predict_state(&filter_, &input, dt);
    eskf_predict_covariance(&filter_);
}

void EskfRosNode::rtkCallback(const nav_msgs::msg::Odometry::SharedPtr msg)
{
    if (!filter_initialized_from_odom_)
    {
        filter_.state.x[0] = msg->pose.pose.position.x;
        filter_.state.x[1] = msg->pose.pose.position.y;
        filter_.state.x[2] = msg->pose.pose.position.z;

        filter_.state.x[3] = msg->twist.twist.linear.x;
        filter_.state.x[4] = msg->twist.twist.linear.y;
        filter_.state.x[5] = msg->twist.twist.linear.z;

        filter_.state.x[6] = msg->pose.pose.orientation.x;
        filter_.state.x[7] = msg->pose.pose.orientation.y;
        filter_.state.x[8] = msg->pose.pose.orientation.z;
        filter_.state.x[9] = msg->pose.pose.orientation.w;

        filter_initialized_from_odom_ = true;

        return;
    }

    EskfMeasurement measurement;

    measurement.y[0] = msg->pose.pose.position.x;
    measurement.y[1] = msg->pose.pose.position.y;
    measurement.y[2] = msg->pose.pose.position.z;

    measurement.y[3] = msg->twist.twist.linear.x;
    measurement.y[4] = msg->twist.twist.linear.y;
    measurement.y[5] = msg->twist.twist.linear.z;

    measurement.y[6] = msg->pose.pose.orientation.x;
    measurement.y[7] = msg->pose.pose.orientation.y;
    measurement.y[8] = msg->pose.pose.orientation.z;
    measurement.y[9] = msg->pose.pose.orientation.w;

    eskf_compute_measurement_jacobians(&filter_);
    eskf_compute_kalman_gain(&filter_);
    eskf_update_state(&filter_, &measurement);
    eskf_update_covariance(&filter_);
}

void EskfRosNode::publishEskfOdometry(const rclcpp::Time &stamp)
{
    nav_msgs::msg::Odometry msg;

    msg.header.stamp = stamp;
    msg.header.frame_id = "odom";
    msg.child_frame_id = "base_link";

    msg.pose.pose.position.x = filter_.state.x[0];
    msg.pose.pose.position.y = filter_.state.x[1];
    msg.pose.pose.position.z = filter_.state.x[2];

    msg.twist.twist.linear.x = filter_.state.x[3];
    msg.twist.twist.linear.y = filter_.state.x[4];
    msg.twist.twist.linear.z = filter_.state.x[5];

    msg.pose.pose.orientation.x = filter_.state.x[6];
    msg.pose.pose.orientation.y = filter_.state.x[7];
    msg.pose.pose.orientation.z = filter_.state.x[8];
    msg.pose.pose.orientation.w = filter_.state.x[9];

    eskf_odom_pub_->publish(msg);
}

void EskfRosNode::publishTimerCallback()
{
    if (!filter_initialized_from_odom_)
    {
        return;
    }

    publishEskfOdometry(last_imu_time_);
}