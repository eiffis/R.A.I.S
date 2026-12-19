#include <gtest/gtest.h>
#include <vector>
#include "perception/nms.hpp"

using perception::Detection;
using perception::suppress;

TEST(Suppress, EmptyInputGivesEmptyOutput)
{
  EXPECT_TRUE(suppress({}, 0.5f).empty());
}

TEST(Suppress, KeepsTheBestOfTwoOverlappingBoxes)
{
  const std::vector<Detection> candidates{
    {cv::Rect2f(5, 5, 100, 100), 0.8f},
    {cv::Rect2f(0, 0, 100, 100), 0.9f},
  };
  const auto kept = suppress(candidates, 0.5f);
  ASSERT_EQ(kept.size(), 1u);
  EXPECT_FLOAT_EQ(kept[0].score, 0.9f);
}

TEST(Suppress, KeepsBoxesThatDoNotOverlap)
{
  const std::vector<Detection> candidates{
    {cv::Rect2f(0, 0, 50, 50), 0.6f},
    {cv::Rect2f(200, 200, 50, 50), 0.9f},
  };
  const auto kept = suppress(candidates, 0.5f);
  ASSERT_EQ(kept.size(), 2u);
  EXPECT_FLOAT_EQ(kept[0].score, 0.9f);
  EXPECT_FLOAT_EQ(kept[1].score, 0.6f);
}

TEST(Suppress, OverlapThresholdDecidesWhatIsADuplicate)
{
  // Intersection 5000, union 15000: overlap of about 0.33.
  const std::vector<Detection> candidates{
    {cv::Rect2f(0, 0, 100, 100), 0.9f},
    {cv::Rect2f(50, 0, 100, 100), 0.8f},
  };
  EXPECT_EQ(suppress(candidates, 0.5f).size(), 2u);
  EXPECT_EQ(suppress(candidates, 0.3f).size(), 1u);
}

TEST(Suppress, EmptyBoxesAreNotDividedByZero)
{
  const std::vector<Detection> candidates{
    {cv::Rect2f(0, 0, 0, 0), 0.9f},
    {cv::Rect2f(0, 0, 0, 0), 0.8f},
  };
  EXPECT_EQ(suppress(candidates, 0.5f).size(), 2u);
}
