#pragma once
#include <memory>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg//laser_scan.hpp"

class lidarListener : public rclcpp::Node
{
	public:
		lidarListener() : rclcpp::Node("lidarListener")
		{
			_laserSubscription = this->create_subscription<sensor_msgs::msg::LaserScan>("/scan", 10, std::bind(&lidarListener::lidarCallback, this, std::placeholders::_1));
		}

	private:
		void lidarCallback(const sensor_msgs::msg::LaserScan::SharedPtr scan)
		{
			for (auto range : scan->ranges) {
				if (range <= scan->range_min || range >= scan->range_max){
					continue;
				}
				if (range <= 0.3f) {
					RCLCPP_INFO(this->get_logger(), "Un obstacle à été détecté à moins de 30 centimètres");
					//Faire en sorte de dire a la node qui controle la vitesse de s'arreter.
				}
			}
		}
		rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr _laserSubscription;
};
