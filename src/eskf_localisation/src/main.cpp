#include "rclcpp/rclcpp.hpp"
#include "eskf_localisation/eskf_ros_node.hpp"

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);

    auto node = std::make_shared<EskfNode>();
    rclcpp::spin(node);

    rclcpp::shutdown();
    return 0;
}
