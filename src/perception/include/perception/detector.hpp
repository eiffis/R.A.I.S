#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <onnxruntime_cxx_api.h>
#include <opencv2/imgproc.hpp>

namespace perception
{

struct Detection
{
  cv::Rect2f box;
  float score;
};

class Detector
{
public:
  Detector(const std::string& modelPath, int targetClass, float minScore, float maxOverlap)
  : _targetClass(targetClass), _minScore(minScore), _maxOverlap(maxOverlap),
    _env(ORT_LOGGING_LEVEL_WARNING, "perception")
  {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(4);
    _session = std::make_unique<Ort::Session>(_env, modelPath.c_str(), options);

    Ort::AllocatorWithDefaultOptions allocator;
    _inputName = _session->GetInputNameAllocated(0, allocator).get();
    _outputName = _session->GetOutputNameAllocated(0, allocator).get();
  }

  std::vector<Detection> detect(const cv::Mat& rgb)
  {
    const float scale = std::min(SIZE / static_cast<float>(rgb.cols),
                                 SIZE / static_cast<float>(rgb.rows));
    const int width = static_cast<int>(std::round(rgb.cols * scale));
    const int height = static_cast<int>(std::round(rgb.rows * scale));
    const int padX = (SIZE - width) / 2;
    const int padY = (SIZE - height) / 2;

    cv::Mat canvas(SIZE, SIZE, CV_8UC3, cv::Scalar(114, 114, 114));
    cv::resize(rgb, canvas(cv::Rect(padX, padY, width, height)), cv::Size(width, height));

    std::vector<float> input(3 * SIZE * SIZE);
    std::vector<cv::Mat> planes;
    for (int c = 0; c < 3; ++c) {
      planes.emplace_back(SIZE, SIZE, CV_32F, input.data() + c * SIZE * SIZE);
    }
    cv::Mat normalized;
    canvas.convertTo(normalized, CV_32F, 1.0 / 255.0);
    cv::split(normalized, planes);

    const std::array<int64_t, 4> shape{1, 3, SIZE, SIZE};
    const auto memory = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    const auto tensor = Ort::Value::CreateTensor<float>(
      memory, input.data(), input.size(), shape.data(), shape.size());

    const char* inputNames[] = {_inputName.c_str()};
    const char* outputNames[] = {_outputName.c_str()};
    const auto outputs = _session->Run(
      Ort::RunOptions{nullptr}, inputNames, &tensor, 1, outputNames, 1);

    const auto outputShape = outputs[0].GetTensorTypeAndShapeInfo().GetShape();
    const int64_t rows = outputShape[1];
    const int64_t count = outputShape[2];
    if (_targetClass < 0 || 4 + _targetClass >= rows) {
      return {};
    }
    const float* data = outputs[0].GetTensorData<float>();

    const cv::Rect2f image(0, 0, static_cast<float>(rgb.cols), static_cast<float>(rgb.rows));
    std::vector<Detection> candidates;
    for (int64_t i = 0; i < count; ++i) {
      const float score = data[(4 + _targetClass) * count + i];
      if (score < _minScore) {
        continue;
      }
      const float w = data[2 * count + i] / scale;
      const float h = data[3 * count + i] / scale;
      const float x = (data[i] - padX) / scale - w / 2;
      const float y = (data[count + i] - padY) / scale - h / 2;
      candidates.push_back({cv::Rect2f(x, y, w, h) & image, score});
    }
    return suppress(candidates);
  }

private:
  static constexpr int SIZE = 640;

  std::vector<Detection> suppress(std::vector<Detection>& candidates) const
  {
    std::sort(candidates.begin(), candidates.end(),
      [](const Detection& a, const Detection& b) {return a.score > b.score;});

    std::vector<Detection> kept;
    for (const auto& candidate : candidates) {
      const bool duplicate = std::any_of(kept.begin(), kept.end(), [&](const Detection& other) {
          const float common = (candidate.box & other.box).area();
          const float total = candidate.box.area() + other.box.area() - common;
          return total > 0 && common / total > _maxOverlap;
        });
      if (!duplicate) {
        kept.push_back(candidate);
      }
    }
    return kept;
  }

  int _targetClass;
  float _minScore;
  float _maxOverlap;
  Ort::Env _env;
  std::unique_ptr<Ort::Session> _session;
  std::string _inputName;
  std::string _outputName;
};

}  // namespace perception
