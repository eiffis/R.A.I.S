#pragma once
#include <memory>
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include <geometry_msgs/msg/transform_stamped.hpp>

#include "navigation/frontier.hpp"

enum class State {
    SEARCH,
    FOLLOW,
    AVOID,
    ESCAPE,
    RECOVER,
    STOP
};

class Navigation : public rclcpp::Node
{
    public:
        Navigation() : Node("navigation_node")
        {
            _velPublisher = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

            _laserSubscription = this->create_subscription<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS(), std::bind(&Navigation::scanCallback, this, std::placeholders::_1));
            _occupancySubscription = this->create_subscription<nav_msgs::msg::OccupancyGrid>("/map", rclcpp::QoS(1).transient_local(), std::bind(&Navigation::mapCallback, this, std::placeholders::_1));

            _tfBuffer = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            _tfListener = std::make_shared<tf2_ros::TransformListener>(*_tfBuffer);

            _controlTimer = this->create_wall_timer(std::chrono::milliseconds(50), std::bind(&Navigation::controlLoop, this));
        }
        ~Navigation() = default;

    private:
        static constexpr double AVOID_DISTANCE = 0.8;   // m : début de l'évitement
        static constexpr double CLEAR_DISTANCE = 1.2;   // m : fin de l'évitement
        static constexpr double ESCAPE_TIME = 2.0;      // s tout droit après le virage
        static constexpr double GOAL_TIMEOUT = 45.0;    // s avant d'abandonner une frontière
        static constexpr double GOAL_REACHED = 0.5;     // m
        static constexpr double SCAN_TIMEOUT = 0.5;     // s sans LiDAR = arrêt
        static constexpr double AVOID_TIMEOUT = 10.0;   // s à tourner avant de se dégager
        static constexpr double RECOVER_TIME = 1.5;     // s de marche arrière
        static constexpr double REAR_CLEARANCE = 0.8;   // m libres exigés pour reculer

        struct Pose { double x; double y; double yaw; };

        std::optional<Pose> robotPose()
        {
            try {
                const auto tf = _tfBuffer->lookupTransform("map", "base_link", tf2::TimePointZero);
                const auto &q = tf.transform.rotation;
                const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                                              1.0 - 2.0 * (q.y * q.y + q.z * q.z));
                return Pose{tf.transform.translation.x, tf.transform.translation.y, yaw};
            } catch (const tf2::TransformException &ex) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "TF indisponible: %s", ex.what());
                return std::nullopt;
            }
        }

        void publish(double linear, double angular)
        {
            geometry_msgs::msg::Twist cmd;
            cmd.linear.x = linear;
            cmd.angular.z = angular;
            _velPublisher->publish(cmd);
        }

        void mapCallback(const nav_msgs::msg::OccupancyGrid::SharedPtr map)
        {
            _map = map;
            if (!_goal) {
                chooseGoal();
            }
        }

        void chooseGoal()
        {
            if (!_map) {
                return;
            }
            const auto pose = robotPose();
            if (!pose) {
                return;
            }
            const frontier::Grid grid{
                static_cast<int>(_map->info.width), static_cast<int>(_map->info.height),
                _map->info.resolution,
                {_map->info.origin.position.x, _map->info.origin.position.y},
                _map->data};
            _goal = frontier::findFrontier(grid, {pose->x, pose->y}, _blacklist);
            if (_goal) {
                _goalStart = this->now();
                RCLCPP_INFO(this->get_logger(), "Nouvelle frontière : (%.2f, %.2f)", _goal->x, _goal->y);
            }
        }

        // Une frontière atteinte, bloquée ou trop longue à rejoindre n'est plus proposée.
        void dropGoal(const char *reason)
        {
            if (!_goal) {
                return;
            }
            RCLCPP_INFO(this->get_logger(), "Frontière abandonnée (%s)", reason);
            _blacklist.push_back(*_goal);
            _goal.reset();
        }

        void explore()
        {
            if (!_goal) {
                chooseGoal();
            }
            if (!_goal) {
                publish(0.0, 0.0);
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Aucune frontière à explorer");
                return;
            }
            const auto pose = robotPose();
            if (!pose) {
                publish(0.0, 0.0);
                return;
            }
            if (std::hypot(_goal->x - pose->x, _goal->y - pose->y) < GOAL_REACHED) {
                dropGoal("atteinte");
                return;
            }
            if ((this->now() - _goalStart).seconds() > GOAL_TIMEOUT) {
                dropGoal("trop longue");
                return;
            }
            const double target = std::atan2(_goal->y - pose->y, _goal->x - pose->x);
            const double error = std::atan2(std::sin(target - pose->yaw), std::cos(target - pose->yaw));
            if (std::abs(error) > 0.3) {
                publish(0.0, error > 0.0 ? 0.4 : -0.4);
            } else {
                publish(0.35, 0.5 * error);
            }
        }

        void controlLoop()
        {
            if (!_hasScan || (this->now() - _lastScan).seconds() > SCAN_TIMEOUT) {
                publish(0.0, 0.0);
                return;
            }
            switch (_state) {
                case State::SEARCH:
                    explore();
                    break;
                case State::AVOID:
                    if ((this->now() - _avoidStart).seconds() > AVOID_TIMEOUT) {
                        RCLCPP_WARN(this->get_logger(), "Robot coincé (devant %.2f m, derrière %.2f m), dégagement", _front, _rear);
                        _state = State::RECOVER;
                        _recoverStart = this->now();
                        publish(0.0, 0.0);
                    } else if (_front > CLEAR_DISTANCE) {
                        _state = State::ESCAPE;
                        _escapeStart = this->now();
                        publish(0.0, 0.0);
                    } else {
                        publish(0.0, 0.4 * _turnDirection);
                    }
                    break;
                case State::ESCAPE:
                    if ((this->now() - _escapeStart).seconds() > ESCAPE_TIME) {
                        _state = State::SEARCH;
                    } else {
                        publish(0.25, 0.0);
                    }
                    break;
                case State::RECOVER:
                    if ((this->now() - _recoverStart).seconds() > RECOVER_TIME) {
                        _turnDirection = -_turnDirection; // on essaie l'autre côté
                        _state = State::AVOID;
                        _avoidStart = this->now();
                    } else {
                        publish(_rear > REAR_CLEARANCE ? -0.15 : 0.0, 0.0);
                    }
                    break;
                case State::FOLLOW:
                    // À venir : suivre la cible détectée par le nœud de perception
                    publish(0.0, 0.0);
                    break;
                case State::STOP:
                    publish(0.0, 0.0);
                    break;
            }
        }

        // Distances minimales devant, à gauche et à droite.
        // L'angle est ramené dans [-pi, pi] : fonctionne aussi avec un scan de 0 à 2*pi.
        void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
        {
            constexpr double FRONT = M_PI / 6.0;
            constexpr double SIDE = M_PI / 2.0;
            double front = scan->range_max;
            double left = scan->range_max;
            double right = scan->range_max;
            double rear = scan->range_max;

            for (std::size_t i = 0; i < scan->ranges.size(); ++i) {
                const double r = scan->ranges[i];
                if (!std::isfinite(r) || r <= scan->range_min) {
                    continue;
                }
                const double raw = scan->angle_min + i * scan->angle_increment;
                const double a = std::atan2(std::sin(raw), std::cos(raw));
                if (std::abs(a) <= FRONT) {
                    front = std::min(front, r);
                } else if (std::abs(a) <= SIDE) {
                    double &side = a > 0.0 ? left : right;
                    side = std::min(side, r);
                } else if (std::abs(a) >= M_PI - FRONT) {
                    rear = std::min(rear, r);
                }
            }

            _front = front;
            _rear = rear;
            _hasScan = true;
            _lastScan = this->now();

            if ((_state == State::SEARCH || _state == State::ESCAPE) && front < AVOID_DISTANCE) {
                RCLCPP_INFO(this->get_logger(), "Obstacle à %.2f m, évitement", front);
                _turnDirection = left >= right ? 1.0 : -1.0;
                _state = State::AVOID;
                _avoidStart = this->now();
                dropGoal("obstacle sur le trajet");
            }
        }

        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr _laserSubscription;
        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr _occupancySubscription;
        rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr _velPublisher;
        rclcpp::TimerBase::SharedPtr _controlTimer;

        std::shared_ptr<tf2_ros::Buffer> _tfBuffer;
        std::shared_ptr<tf2_ros::TransformListener> _tfListener;

        nav_msgs::msg::OccupancyGrid::SharedPtr _map;
        std::optional<frontier::Point> _goal;
        std::vector<frontier::Point> _blacklist;
        rclcpp::Time _goalStart;
        rclcpp::Time _escapeStart;
        rclcpp::Time _avoidStart;
        rclcpp::Time _recoverStart;
        rclcpp::Time _lastScan;

        State _state{State::SEARCH};
        double _front{0.0};
        double _rear{0.0};
        double _turnDirection{1.0};
        bool _hasScan{false};
};
