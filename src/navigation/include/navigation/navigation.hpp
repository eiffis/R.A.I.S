#pragma once
#include <cmath>
#include <memory>
#include <optional>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "nav2_msgs/action/navigate_to_pose.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include "navigation/frontier.hpp"

class Navigation : public rclcpp::Node
{
    public:
        using NavigateToPose = nav2_msgs::action::NavigateToPose;
        using GoalHandle = rclcpp_action::ClientGoalHandle<NavigateToPose>;

        Navigation() : Node("navigation_node")
        {
            _mapSubscription = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
                "/map", rclcpp::QoS(1).transient_local(),
                [this](const nav_msgs::msg::OccupancyGrid::SharedPtr map) { _map = map; });
            _visionSubscription = this->create_subscription<vision_msgs::msg::Detection2DArray>(
                "/detections", rclcpp::QoS(10),
                [this](const vision_msgs::msg::Detection2DArray::SharedPtr detect) {
                    _closest.reset();

                    double bestArea = 0.0;
                    for (const auto &detection : detect->detections) {
                        const double area = detection.bbox.size_x * detection.bbox.size_y;
                        if (area > bestArea) {
                            bestArea = area;
                            _closest = detection.bbox;
                        }
                    }
                    if (!_closest || _fx == 0.0) {
                        return;
                    }
                    const double u = _closest->center.position.x;
                    const double quarter = _closest->size_x / 4.0;
                    const double angle = std::atan2(_cx - u, _fx);
                    const auto distance = targetDistance(std::atan2(_cx - (u + quarter), _fx),
                                                         std::atan2(_cx - (u - quarter), _fx));
                    if (distance) {
                        const auto position = toMap(angle, *distance);
                        if (position) {
                            _target = position;
                            _targetSeen = this->now();
                            RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                                "Cible en (%.2f, %.2f), à %.2f m", position->x, position->y, *distance);
                        }
                    }
                });

            _cameraSubscription = this->create_subscription<sensor_msgs::msg::CameraInfo>("front_stereo_camera/left/camera_info", rclcpp::SensorDataQoS(), [this](const sensor_msgs::msg::CameraInfo::SharedPtr cam) {
                    if (!cam) {
                        return;
                    }
                    _fx = cam->k[0];
                    _cx = cam->k[2];

                });
            _scanSubscription = this->create_subscription<sensor_msgs::msg::LaserScan>(
                "/scan", rclcpp::SensorDataQoS(),
                [this](const sensor_msgs::msg::LaserScan::SharedPtr scan) { _scan = scan; });

            _client = rclcpp_action::create_client<NavigateToPose>(this, "navigate_to_pose");
            _tfBuffer = std::make_shared<tf2_ros::Buffer>(this->get_clock());
            _tfListener = std::make_shared<tf2_ros::TransformListener>(*_tfBuffer);
            _timer = this->create_wall_timer(std::chrono::seconds(1), [this]() { step(); });
        }

    private:
        static constexpr double GOAL_TIMEOUT = 90.0;

        void follow()
        {
            if (!_client->action_server_is_ready()) {
                return;
            }
            if (_goal) {
                _goal.reset();
                ++_goalId;
            }
            geometry_msgs::msg::TransformStamped tf;
            try {
                tf = _tfBuffer->lookupTransform("map", "base_link", tf2::TimePointZero);
            } catch (const tf2::TransformException &) {
                return;
            }
            const double x = tf.transform.translation.x;
            const double y = tf.transform.translation.y;
            const auto &q = tf.transform.rotation;
            const double heading = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

            const double yaw = std::atan2(_target->y - y, _target->x - x);
            const double advance = std::hypot(_target->x - x, _target->y - y) - STANDOFF;
            frontier::Point wanted{x, y};
            if (advance > 0.2) {
                wanted = {x + advance * std::cos(yaw), y + advance * std::sin(yaw)};
            } else if (std::abs(std::remainder(yaw - heading, 2.0 * M_PI)) < 0.3) {
                _client->async_cancel_all_goals();
                _followGoal.reset();
                return;
            }
            if (_followGoal && std::hypot(wanted.x - _followGoal->x, wanted.y - _followGoal->y) < 0.3 &&
                std::abs(std::remainder(yaw - _followYaw, 2.0 * M_PI)) < 0.3) {
                return;
            }
            NavigateToPose::Goal goal;
            goal.pose.header.frame_id = "map";
            goal.pose.header.stamp = this->now();
            goal.pose.pose.position.x = wanted.x;
            goal.pose.pose.position.y = wanted.y;
            goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
            goal.pose.pose.orientation.w = std::cos(yaw / 2.0);
            _followGoal = wanted;
            _followYaw = yaw;
            RCLCPP_INFO(this->get_logger(), "Suivi : (%.2f, %.2f)", wanted.x, wanted.y);
            _client->async_send_goal(goal);
        }


        void step()
        {
            if (_target && (this->now() - _targetSeen).seconds() < LOST_AFTER) {
                follow();
                return;
            }
            _followGoal.reset();
            if (_goal) {
                if ((this->now() - _goalStart).seconds() > GOAL_TIMEOUT) {
                    _client->async_cancel_all_goals();
                    finish("trop longue", true);
                }
                return;
            }
            if (!_map || !_client->action_server_is_ready()) {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "En attente de la carte et de Nav2");
                return;
            }

            geometry_msgs::msg::TransformStamped tf;
            try {
                tf = _tfBuffer->lookupTransform("map", "base_link", tf2::TimePointZero);
            } catch (const tf2::TransformException &ex) {
                RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "TF indisponible: %s", ex.what());
                return;
            }
            const frontier::Point robot{tf.transform.translation.x, tf.transform.translation.y};
            const frontier::Grid grid{
                static_cast<int>(_map->info.width), static_cast<int>(_map->info.height),
                _map->info.resolution,
                {_map->info.origin.position.x, _map->info.origin.position.y},
                _map->data};

            const auto target = frontier::findFrontier(grid, robot, _blacklist);
            if (!target) {
                RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 5000, "Aucune frontière à explorer");
                return;
            }
            send(*target, robot);
        }

        void send(const frontier::Point &target, const frontier::Point &robot)
        {
            const double yaw = std::atan2(target.y - robot.y, target.x - robot.x);
            NavigateToPose::Goal goal;
            goal.pose.header.frame_id = "map";
            goal.pose.header.stamp = this->now();
            goal.pose.pose.position.x = target.x;
            goal.pose.pose.position.y = target.y;
            goal.pose.pose.orientation.z = std::sin(yaw / 2.0);
            goal.pose.pose.orientation.w = std::cos(yaw / 2.0);

            _goal = target;
            _goalStart = this->now();
            const int id = ++_goalId;

            rclcpp_action::Client<NavigateToPose>::SendGoalOptions options;
            options.goal_response_callback = [this, id](const GoalHandle::SharedPtr &handle) {
                if (id == _goalId && !handle) {
                    finish("refusée par Nav2", false);
                }
            };
            options.result_callback = [this, id](const GoalHandle::WrappedResult &result) {
                if (id != _goalId) {
                    return;
                }
                const bool reached = result.code == rclcpp_action::ResultCode::SUCCEEDED;
                finish(reached ? "atteinte" : "inaccessible", true);
            };
            RCLCPP_INFO(this->get_logger(), "Nouvelle frontière : (%.2f, %.2f)", target.x, target.y);
            _client->async_send_goal(goal, options);
        }

        void finish(const char *reason, bool ban)
        {
            if (!_goal) {
                return;
            }
            RCLCPP_INFO(this->get_logger(), "Frontière %s", reason);
            if (ban) {
                _blacklist.push_back(*_goal);
            }
            _goal.reset();
            ++_goalId;
        }


        std::optional<double> targetDistance(double angleRight, double angleLeft)
        {
            if (!_scan) {
                return std::nullopt;
                }
                geometry_msgs::msg::TransformStamped lidar, camera;
                try {
                    lidar = _tfBuffer->lookupTransform("base_link", _scan->header.frame_id, tf2::TimePointZero);
                    camera = _tfBuffer->lookupTransform("base_link", "front_stereo_camera_left", tf2::TimePointZero);
                } catch (const tf2::TransformException &) {
                    return std::nullopt;
                }
                const auto &q = lidar.transform.rotation;
                const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));

                std::optional<double> best;
                for (size_t i = 0; i < _scan->ranges.size(); ++i) {
                    const double range = _scan->ranges[i];
                    if (!std::isfinite(range) || range < _scan->range_min || range > _scan->range_max) {
                        continue;
                    }
                    const double a = yaw + _scan->angle_min + i * _scan->angle_increment;
                    const double dx = lidar.transform.translation.x + range * std::cos(a) - camera.transform.translation.x;
                    const double dy = lidar.transform.translation.y + range * std::sin(a) - camera.transform.translation.y;
                    const double angle = std::atan2(dy, dx);
                    if (angle < angleRight || angle > angleLeft) {
                        continue;
                    }
                    const double distance = std::hypot(dx, dy);
                    if (!best || distance < *best) {
                        best = distance;
                    }
                }
            return best;
        }

        std::optional<frontier::Point> toMap(double angle, double distance)
        {
            geometry_msgs::msg::TransformStamped robot, camera;
            try {
                robot = _tfBuffer->lookupTransform("map", "base_link", tf2::TimePointZero);
                camera = _tfBuffer->lookupTransform("base_link", "front_stereo_camera_left", tf2::TimePointZero);
            } catch (const tf2::TransformException &) {
                return std::nullopt;
            }
            const double x = camera.transform.translation.x + distance * std::cos(angle);
            const double y = camera.transform.translation.y + distance * std::sin(angle);
            const auto &q = robot.transform.rotation;
            const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
            return frontier::Point{
                robot.transform.translation.x + std::cos(yaw) * x - std::sin(yaw) * y,
                robot.transform.translation.y + std::sin(yaw) * x + std::cos(yaw) * y};
        }


        rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr _mapSubscription;
        rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr _visionSubscription;
        rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr _cameraSubscription;
        rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr _scanSubscription;

        rclcpp_action::Client<NavigateToPose>::SharedPtr _client;

        rclcpp::TimerBase::SharedPtr _timer;

        std::shared_ptr<tf2_ros::Buffer> _tfBuffer;
        std::shared_ptr<tf2_ros::TransformListener> _tfListener;

        nav_msgs::msg::OccupancyGrid::SharedPtr _map;
        std::optional<vision_msgs::msg::BoundingBox2D> _closest;
       sensor_msgs::msg::LaserScan::SharedPtr _scan;
        std::optional<frontier::Point> _goal;
        std::optional<frontier::Point> _target;
        std::vector<frontier::Point> _blacklist;
        rclcpp::Time _goalStart;
        rclcpp::Time _targetSeen;
        int _goalId{0};
        double _fx{0.0};
        double _cx{0.0};
        static constexpr double STANDOFF = 1.5;
        static constexpr double LOST_AFTER = 3.0;
        std::optional<frontier::Point> _followGoal;
        double _followYaw{0.0};
};
