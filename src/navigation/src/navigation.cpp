#include "navigation/navigation.hpp"


int main(int ac, char **argv)
{
    rclcpp::init(ac, argv);
    rclcpp::spin(std::make_shared<Navigation>());
    rclcpp::shutdown();
    return 0;
}
