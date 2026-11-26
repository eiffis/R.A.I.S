#include "navigation/lidarListener.hpp"


int main(int ac, char **argv)
{
    rclcpp::init(ac, argv);
    rclcpp::spin(std::make_shared<lidarListener>());
    rclcpp::shutdown();
    return 0;
}
