#pragma once
#include "rclcpp/rclcpp.hpp"
#include <memory>
#include <cmath>

#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"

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
            _odomSubscription = this->create_subscription<nav_msgs::msg::Odometry>("/chassis/odom", rclcpp::SensorDataQoS(), std::bind(&Navigation::odomCallback, this, std::placeholders::_1));

            _controlTimer = this->create_wall_timer(std::chrono::milliseconds(500), std::bind(&Navigation::controlLoop, this));
            _state = State::SEARCH;
        }
        ~Navigation() = default;
    private:

        float getFrontMinDistance(const sensor_msgs::msg::LaserScan::SharedPtr &scan)const
        {
            constexpr float HALF_CONE = 0.5236f;
            int idx_min = static_cast<int>((-HALF_CONE - scan->angle_min) / scan->angle_increment);
            int idx_max = static_cast<int>(( HALF_CONE - scan->angle_min) / scan->angle_increment);

            idx_min = std::max(0, idx_min);
            idx_max = std::min(static_cast<int>(scan->ranges.size()) - 1, idx_max);

            float min_dist = scan->range_max;
            for (int i = idx_min; i <= idx_max; ++i) {
                float r = scan->ranges[i];
                if (std::isfinite(r) && r > scan->range_min && r < min_dist) {
                    min_dist = r;
                }
            }
            return min_dist;
        }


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


        void avoidObstacle()
        {
            if (!_hasOdometry){
                return;
            }
            if (!_isTurning) {
                _startYaw = _currentYawAngle;
                _isTurning = true;
            }
            geometry_msgs::msg::Twist cmd;
            double delta = std::atan2(std::sin(_currentYawAngle - _startYaw), std::cos(_currentYawAngle - _startYaw));
            if (std::abs(delta) < M_PI_2) {
                cmd.linear.x = 0.0;
                cmd.angular.z = 0.2;
            } else {
                cmd.linear.x = 0.0;
                cmd.angular.z = 0.0;
                _isTurning = false;
                _state = State::SEARCH;
            }
            _velPublisher->publish(cmd);
        }


        void stop()
        {
            RCLCPP_INFO(this->get_logger(), "Danger détecté, arrêt des moteurs");
            geometry_msgs::msg::Twist cmd;
            cmd.angular.x = 0.0;
            cmd.angular.y = 0.0;
            cmd.angular.z = 0.0;
            cmd.linear.x = 0.0;
            cmd.linear.y = 0.0;
            cmd.linear.z = 0.0;
            _velPublisher->publish(cmd);
        }


        void controlLoop()
        {
            switch (_state) {
                case State::SEARCH:
                    moveForward();
                    break;
                case State::AVOID:
                    avoidObstacle();
                    break;
                case State::FOLLOW:
                    break;
                    // Faire suivre en fonction du déplacement de la cible
                case State::STOP:
                    stop();
                    break;
                    // Tout arreter
            }
            return;
        }


        void odomCallback(const nav_msgs::msg::Odometry::SharedPtr message)
        {
            const auto quaternion = message->pose.pose.orientation;
            _currentYawAngle = std::atan2(2.0f * (quaternion.w * quaternion.y) + (quaternion.x * quaternion.z), 1.0f - (2.0f * ((quaternion.y * quaternion.y) + (quaternion.z * quaternion.z))));
            _hasOdometry = true;
        }


        void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr message)
        {
            if (message == nullptr)
            {
                _state = State::STOP;
                return;
            }
            _distance.timestamp = message->header.stamp.sec;
            _distance.minRange = static_cast<float>(getFrontMinDistance(message));
            if (_distance.minRange <= 1.5f) {
                    RCLCPP_INFO(this->get_logger(), "Un obstacle à été détecté à %.2f mètres\n", _distance.minRange);
                    RCLCPP_INFO(this->get_logger(), "Passage en mode évitement");
                    _state = State::AVOID;
            }
        }


        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr _laserSubscription;
        rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr _odomSubscription;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr _velPublisher;
        rclcpp::TimerBase::SharedPtr _controlTimer;

        minimalDistance _distance;
        State _state;
        double _currentYawAngle;
        double _startYaw;
        bool _hasOdometry;
        bool _isTurning;
};
