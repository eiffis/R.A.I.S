#pragma once
#include "rclcpp/rclcpp.hpp"
#include <chrono>
#include "geometry_msgs/msg/twist.hpp"
#include "common/linearMath.hpp"

class velocityPublisher : public rclcpp::Node
{
    public:
        velocityPublisher() : rclcpp::Node("velocityPublisher"){
            _timer = this->create_wall_timer(std::chrono::milliseconds(500), std::bind(&velocityPublisher::timerCallback, this));
            _velPublisher = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        }

    private:
        void timerCallback()
        {
            linear linearSpeed(0.5f, 0.0f, 0.0f);
            angular angularSpeed(0.0f, 0.0f, 0.0f);
            auto message = geometry_msgs::msg::Twist();
            message.linear.set__x(linearSpeed.getX());
            message.linear.set__y(linearSpeed.getY());
            message.linear.set__z(linearSpeed.getZ());
            message.angular.set__x(angularSpeed.getX());
            message.angular.set__y(angularSpeed.getY());
            message.angular.set__z(angularSpeed.getZ());
            RCLCPP_INFO(this->get_logger(), "Publishing on /cmd_vel :\n");
            RCLCPP_INFO(this->get_logger(), "linear: {x: %f, y: %f, z: %f}\n", linearSpeed.getX(), linearSpeed.getY(), linearSpeed.getZ());
            RCLCPP_INFO(this->get_logger(), "angular: {x: %f, y: %f, z: %f}\n", angularSpeed.getX(), angularSpeed.getY(), angularSpeed.getZ());
            _velPublisher->publish(message);
        }
        rclcpp::TimerBase::SharedPtr _timer;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr _velPublisher;

};
