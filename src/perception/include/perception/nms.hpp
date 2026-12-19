#pragma once

#include <algorithm>
#include <vector>

#include <opencv2/core.hpp>

namespace perception
{

struct Detection
{
  cv::Rect2f box;
  float score;
};

// Keeps the best box of each group of boxes that overlap by more than maxOverlap (IoU).
inline std::vector<Detection> suppress(std::vector<Detection> candidates, float maxOverlap)
{
  std::sort(candidates.begin(), candidates.end(),
    [](const Detection& a, const Detection& b) {return a.score > b.score;});

  std::vector<Detection> kept;
  for (const auto& candidate : candidates) {
    const bool duplicate = std::any_of(kept.begin(), kept.end(), [&](const Detection& other) {
        const float common = (candidate.box & other.box).area();
        const float total = candidate.box.area() + other.box.area() - common;
        return total > 0 && common / total > maxOverlap;
      });
    if (!duplicate) {
      kept.push_back(candidate);
    }
  }
  return kept;
}

}// namespace perception
