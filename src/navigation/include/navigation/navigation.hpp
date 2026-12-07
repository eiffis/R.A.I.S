#pragma once
#include <memory>
#include <cmath>

#include "rclcpp/rclcpp.hpp"
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include <geometry_msgs/msg/transform_stamped.hpp>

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
            _occupancySubscription = this->create_subscription<nav_msgs::msg::OccupancyGrid>("/map", rclcpp::QoS(1).transient_local(), std::bind(&Navigation::exploration, this, std::placeholders::_1));

            _controlTimer = this->create_wall_timer(std::chrono::milliseconds(50), std::bind(&Navigation::controlLoop, this));

            _state = State::SEARCH;

            _tfBuffer = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            _tfListener = std::make_shared<tf2_ros::TransformListener>(*_tfBuffer);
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

        void exploration(const nav_msgs::msg::OccupancyGrid::SharedPtr &map)
        {
            const int width = static_cast<int>(map->info.width);
            const int height = static_cast<int>(map->info.height);
            const double res = map->info.resolution;
            const double ox = map->info.origin.position.x;
            const double oy = map->info.origin.position.y;

            double bestDistance =std::numeric_limits<double>::max();
            bool found = false;

            for (int gy = 1; gy < height - 1; gy++) {
                for (int gx = 1; gx < width - 1; gx ++) {
                    int index = gy * width + gx;
                    if (map->data[index] != 0){
                        continue;
                    }
                    int neighbour[4] =
                    {
                        map->data[index - 1],
                        map->data[index + 1],
                        map->data[index - width],
                        map->data[index + width]
                    };

                    bool unknowCell =(neighbour[0] == -1 || neighbour[1] == -1 || neighbour[2] == -1 || neighbour[3] == -1);
                    bool wallCell = (neighbour[0] == 100 || neighbour[1] == 100 || neighbour[2] == 100 || neighbour[3] == 100);

                    if (unknowCell && !wallCell)
                    {
                        double robot_x = 0.0;
                        double robot_y = 0.0;
                        try {
                            auto tf = _tfBuffer->lookupTransform("map", "base_link", tf2::TimePointZero);
                            robot_x = tf.transform.translation.x;
                            robot_y = tf.transform.translation.y;
                        } catch (const tf2::TransformException &ex) {
                            RCLCPP_WARN(this->get_logger(), "TF indisponible: %s", ex.what());
                            return;
                        }
                        double wx = ox + (gx + 0.5) * res;
                        double wy = oy + (gy + 0.5) * res;
                        double dist = std::hypot(wx - robot_x, wy - robot_y);

                        if (dist > 0.5 && dist < bestDistance) {
                            bestDistance = dist;
                            _frontierX = wx;
                            _frontierY = wy;
                            found = true;
                        }
                    }
                }
            }
            _hasFrontier = found;
        }


        void moveForward()
        {
            geometry_msgs::msg::Twist cmd;

            if (!_hasFrontier) {
                cmd.linear.x = 0.3;
                cmd.angular.z = 0.0;
                _velPublisher->publish(cmd);
                return;
            }

            double robot_x = 0.0;
            double robot_y = 0.0;
            double robot_yaw = 0.0;
            try {
                auto tf = _tfBuffer->lookupTransform("map", "base_link", tf2::TimePointZero);
                robot_x = tf.transform.translation.x;
                robot_y = tf.transform.translation.y;
                const auto &q = tf.transform.rotation;
                robot_yaw = std::atan2(
                    2.0 * (q.w * q.z + q.x * q.y),
                    1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            } catch (const tf2::TransformException &) {
                return;
            }
            double target_yaw = std::atan2(_frontierY - robot_y, _frontierX - robot_x);
            double err_yaw = std::atan2(std::sin(target_yaw - robot_yaw), std::cos(target_yaw - robot_yaw));

            if (std::abs(err_yaw) > 0.3) {
                cmd.linear.x = 0.0;
                cmd.angular.z = (err_yaw > 0.0) ? 0.4 : -0.4;
            } else {
                cmd.linear.x = 0.35;
                cmd.angular.z = 0.5 * err_yaw;
            }
            _velPublisher->publish(cmd);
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
            _currentYawAngle = std::atan2(2.0f * (quaternion.w * quaternion.z + quaternion.x * quaternion.y) + (quaternion.x * quaternion.z), 1.0f - (2.0f * ((quaternion.y * quaternion.y) + (quaternion.z * quaternion.z))));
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
        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr _occupancySubscription;

        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr _velPublisher;

        rclcpp::TimerBase::SharedPtr _controlTimer;

        std::shared_ptr<tf2_ros::Buffer> _tfBuffer;
        std::shared_ptr<tf2_ros::TransformListener> _tfListener;

        minimalDistance _distance;
        State _state;
        double _currentYawAngle;
        double _startYaw;
        bool _hasOdometry{false};
        bool _isTurning{false};
        bool _hasFrontier{false};
        double _frontierX{false};
        double _frontierY{false};
};
