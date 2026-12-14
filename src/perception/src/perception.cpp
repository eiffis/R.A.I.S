#include "perception/perception.hpp"

#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <string>

Perception::Perception()
: Node("perception_node")
{
  const char* home = std::getenv("HOME");
  const auto model = declare_parameter<std::string>(
    "model_path", std::string(home ? home : "") + "/models/yolo11n.onnx");
  const auto topic = declare_parameter<std::string>(
    "image_topic", "/front_stereo_camera/left/image_raw");
  _targetClass = static_cast<int>(declare_parameter<int>("target_class", 0));
  const auto minScore = declare_parameter<double>("min_score", 0.5);
  const auto maxOverlap = declare_parameter<double>("max_overlap", 0.45);

  _detector = std::make_unique<perception::Detector>(
    model, _targetClass,
    static_cast<float>(minScore), static_cast<float>(maxOverlap));

  _detections = create_publisher<vision_msgs::msg::Detection2DArray>("detections", 10);
  _debugImage = create_publisher<sensor_msgs::msg::Image>("detections/image", 1);
  _images = create_subscription<sensor_msgs::msg::Image>(
    topic, rclcpp::SensorDataQoS().keep_last(1),
    [this](sensor_msgs::msg::Image::ConstSharedPtr msg) {onImage(*msg);});

  RCLCPP_INFO(get_logger(), "Modèle chargé : %s", model.c_str());
}

void Perception::onImage(const sensor_msgs::msg::Image& msg)
{
  const bool bgr = msg.encoding == "bgr8";
  if (!bgr && msg.encoding != "rgb8") {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
      "Encodage non géré : %s", msg.encoding.c_str());
    return;
  }
  cv::Mat image(static_cast<int>(msg.height), static_cast<int>(msg.width), CV_8UC3,
    const_cast<uint8_t*>(msg.data.data()), msg.step);
  cv::Mat rgb = image;
  if (bgr) {
    cv::cvtColor(image, rgb, cv::COLOR_BGR2RGB);
  }

  const auto start = std::chrono::steady_clock::now();
  const auto found = _detector->detect(rgb);
  const std::chrono::duration<double, std::milli> elapsed =
    std::chrono::steady_clock::now() - start;

  vision_msgs::msg::Detection2DArray array;
  array.header = msg.header;
  for (const auto& detection : found) {
    vision_msgs::msg::Detection2D item;
    item.header = msg.header;
    item.bbox.center.position.x = detection.box.x + detection.box.width / 2;
    item.bbox.center.position.y = detection.box.y + detection.box.height / 2;
    item.bbox.size_x = detection.box.width;
    item.bbox.size_y = detection.box.height;
    vision_msgs::msg::ObjectHypothesisWithPose result;
    result.hypothesis.class_id = std::to_string(_targetClass);
    result.hypothesis.score = detection.score;
    item.results.push_back(result);
    array.detections.push_back(item);
  }
  _detections->publish(array);

  RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000,
    "%zu détection(s), %.0f ms", found.size(), elapsed.count());

  if (_debugImage->get_subscription_count() > 0) {
    publishDebugImage(msg, rgb, found);
  }
}

void Perception::publishDebugImage(const sensor_msgs::msg::Image& msg, const cv::Mat& rgb,
  const std::vector<perception::Detection>& found)
{
  cv::Mat small;
  cv::resize(rgb, small, cv::Size(), 0.5, 0.5, cv::INTER_AREA);
  for (const auto& detection : found) {
    const cv::Rect box(
      static_cast<int>(detection.box.x / 2), static_cast<int>(detection.box.y / 2),
      static_cast<int>(detection.box.width / 2), static_cast<int>(detection.box.height / 2));
    cv::rectangle(small, box, cv::Scalar(0, 255, 0), 3);
  }

  sensor_msgs::msg::Image out;
  out.header = msg.header;
  out.height = small.rows;
  out.width = small.cols;
  out.encoding = "rgb8";
  out.step = small.cols * 3;
  out.data.assign(small.data, small.data + small.total() * small.elemSize());
  _debugImage->publish(out);
}

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Perception>());
  rclcpp::shutdown();
  return 0;
}
