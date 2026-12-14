#pragma once

#include <memory>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <vision_msgs/msg/detection2_d_array.hpp>

#include "perception/detector.hpp"

class Perception : public rclcpp::Node
{
public:
  Perception();

private:
  void onImage(const sensor_msgs::msg::Image& msg);
  void publishDebugImage(const sensor_msgs::msg::Image& msg, const cv::Mat& rgb,
    const std::vector<perception::Detection>& found);

  std::unique_ptr<perception::Detector> _detector;
  int _targetClass{0};
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr _detections;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr _debugImage;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr _images;
};
