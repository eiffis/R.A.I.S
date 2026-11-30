#pragma once
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include <cmath>
#include "sensor_msgs/msg//laser_scan.hpp"

class lidarListener : public rclcpp::Node
{
	public:
		lidarListener() : rclcpp::Node("lidarListener")
		{
			_laserSubscription = this->create_subscription<sensor_msgs::msg::LaserScan>("/scan", rclcpp::SensorDataQoS(), std::bind(&lidarListener::lidarCallback, this, std::placeholders::_1));
		}

	private:
		void lidarCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
		{
			for (auto range : scan->ranges) {
				if (!std::isfinite(range) || range <= scan->range_min || range >= scan->range_max){
					continue;
				}
				if (range <= 1.5f) {
					RCLCPP_INFO(this->get_logger(), "Un obstacle à été détecté à %.2f mètres\n", range);
					//Faire en sorte de dire a la node qui controle la vitesse de s'arreter. AVOID event
				}
			}
		}
		rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr _laserSubscription;
};
