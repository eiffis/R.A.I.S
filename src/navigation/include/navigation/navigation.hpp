#pragma once
#include "rclcpp/rclcpp.hpp"
#include <memory>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "common/linearMath.hpp"

enum class State {
    SEARCH,
    FOLLOW,
    AVOID,
    STOP
};

struct minimalDistance
{
    time_t timestamp;
    float minRange;
};

class Navigation : public rclcpp::Node
{
    public:
        Navigation() : Node("navigation_node")
        {
            _velPublisher = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
            _laserSubscription = this->create_subscription<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS(), std::bind(&Navigation::scanCallback, this, std::placeholders::_1));
            _controlTimer = this->create_wall_timer(std::chrono::milliseconds(500), std::bind(&Navigation::controlLoop, this));
            _state = State::SEARCH;
        }
        ~Navigation() = default;
    private:
        void moveForward()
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
        void controlLoop()
        {
            switch (_state) {
                case State::SEARCH:
                    moveForward();
                case State::AVOID:
                    // Faire une fonction qui tourne à 90deg check et appelle move forward, sinon recheck
            }
        }
        void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr message)
        {
            if (message == nullptr)
            {
                _state = State::STOP;
                return;
            }
            _distance.timestamp = message->header.stamp.sec;
            for (auto range : message->ranges) {
				if (!std::isfinite(range) || range <= message->range_min || range >= message->range_max){
					continue;
				}
				if (range <= 1.5f) {
					RCLCPP_INFO(this->get_logger(), "Un obstacle à été détecté à %.2f mètres\n", range);
                    RCLCPP_INFO(this->get_logger(), "Passage en mode évitement");
                    _distance.minRange =  static_cast<float>(range);
                    _state = State::AVOID;
                    break;
				}
			}
        }
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr _laserSubscription;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr _velPublisher;
        rclcpp::TimerBase::SharedPtr _controlTimer;
        minimalDistance _distance;
        State _state;
};
