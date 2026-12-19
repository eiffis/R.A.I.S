#include <gtest/gtest.h>
#include <cstdint>
#include <vector>
#include "navigation/frontier.hpp"

namespace {

constexpr int kSize = 20;

std::vector<int8_t> filled(int8_t value)
{
  return std::vector<int8_t>(kSize * kSize, value);
}

}// namespace

TEST(FrontierCell, FreeCellNextToUnknownIsFrontier)
{
  auto data = filled(0);
  data[10 * kSize + 10] = -1;
  const frontier::Grid g{kSize, kSize, 1.0, {0.0, 0.0}, data};
  EXPECT_TRUE(frontier::isFrontierCell(g, 9, 10));
}

TEST(FrontierCell, WallNeighbourDisqualifies)
{
  auto data = filled(0);
  data[10 * kSize + 10] = -1;
  data[11 * kSize + 9] = 100;
  const frontier::Grid g{kSize, kSize, 1.0, {0.0, 0.0}, data};
  EXPECT_FALSE(frontier::isFrontierCell(g, 9, 10));
}

TEST(FindFrontier, FullyExploredMapHasNone)
{
  const auto data = filled(0);
  const frontier::Grid g{kSize, kSize, 1.0, {0.0, 0.0}, data};
  EXPECT_FALSE(frontier::findFrontier(g, {1.0, 1.0}, {}).has_value());
}

TEST(FindFrontier, FindsTheEdgeOfTheUnknownArea)
{
  auto data = filled(0);
  for (int y = 0; y < kSize; ++y) {
    for (int x = 10; x < kSize; ++x) {
      data[y * kSize + x] = -1;
    }
  }
  const frontier::Grid g{kSize, kSize, 1.0, {0.0, 0.0}, data};
  const auto target = frontier::findFrontier(g, {1.0, 1.0}, {});
  ASSERT_TRUE(target.has_value());
  EXPECT_DOUBLE_EQ(target->x, 9.5);
  EXPECT_NEAR(target->y, 10.0, 0.5);
}

TEST(FindFrontier, IgnoresTinyClusters)
{
  auto data = filled(0);
  data[10 * kSize + 10] = -1;
  const frontier::Grid g{kSize, kSize, 1.0, {0.0, 0.0}, data};
  EXPECT_FALSE(frontier::findFrontier(g, {1.0, 1.0}, {}).has_value());
}

TEST(FindFrontier, SkipsBlacklistedTarget)
{
  auto data = filled(0);
  for (int y = 0; y < kSize; ++y) {
    for (int x = 10; x < kSize; ++x) {
      data[y * kSize + x] = -1;
    }
  }
  const frontier::Grid g{kSize, kSize, 1.0, {0.0, 0.0}, data};
  const std::vector<frontier::Point> blacklist{{9.5, 10.0}};
  EXPECT_FALSE(frontier::findFrontier(g, {1.0, 1.0}, blacklist).has_value());
}
