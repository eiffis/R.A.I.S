#include "navigation/velocityPublisher.hpp"



int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<velocityPublisher>());
    rclcpp::shutdown();
    return 0;
}
