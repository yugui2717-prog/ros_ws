// SPDX-License-Identifier: Apache-2.0
#include <cmath>
#include <cstring>
#include <sstream>
#include <limits>
#include <stdexcept>

#include "gtest/gtest.h"
#include "projection.hpp"
#include "scan_filter.hpp"

namespace mid360_mapping
{
namespace
{
class GridTest : public ::testing::Test
{
protected:
  Settings settings{0.1, 10.0, 0.31, 0.08, 1.0, 0.4, 5.0};
  Projection grid{settings};
  const Point sensor{0.05, 0.05, 0.0};

  int value(double x, double y)
  {
    const auto ix = static_cast<int>(std::floor((x - grid.origin()) / settings.resolution));
    const auto iy = static_cast<int>(std::floor((y - grid.origin()) / settings.resolution));
    return grid.data().at(iy * grid.size() + ix);
  }

  void repeat(const std::vector<Point> & scan, int count = 2)
  {
    for (int i = 0; i < count; ++i) {
      grid.integrate(sensor, scan);
    }
  }
};

TEST_F(GridTest, KeepsOneCentimeterFloorFreeAndTwentyCentimeterStepOccupied)
{
  repeat({{2.05, 0.05, -0.30}, {0.05, 2.05, -0.11}, {0.05, 1.15, -0.31}});
  EXPECT_EQ(value(2.05, 0.05), 0);
  EXPECT_EQ(value(0.05, 2.05), 100);
  EXPECT_EQ(value(0.05, 1.05), 0);
  EXPECT_EQ(value(0.05, 2.15), -1);
  EXPECT_EQ(value(-1.05, 0.05), -1);
}

TEST_F(GridTest, NearestObstacleOccludesFloorInSameSectorInEitherOrder)
{
  const Point obstacle{-1.05, 0.05, 0.2};
  const Point floor{-3.05, 0.05, -0.31};
  const Point near_floor{-0.55, 0.05, -0.31};
  grid.integrate(sensor, {obstacle, floor, near_floor});
  grid.integrate(sensor, {floor, near_floor, obstacle});
  EXPECT_EQ(value(-1.05, 0.05), 100);
  EXPECT_EQ(value(-0.55, 0.05), 0);
  EXPECT_EQ(value(-2.05, 0.05), -1);
  EXPECT_EQ(value(-3.05, 0.05), -1);
}

TEST_F(GridTest, RejectsSelfCeilingDropAndNonFiniteReturnsWithoutClearing)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(grid.integrate(
    sensor,
    {{nan, 1, 0}, {0, nan, 0}, {0, 1, nan}, {0.3, 0.05, 0}, {1, 1, 3.5}, {1, 1, -0.8}, {6, 0, 0}}));
  EXPECT_FALSE(grid.integrate({nan, 0, 0}, {{1, 1, 0}}));
  EXPECT_FALSE(grid.integrate(sensor, {}));
}

TEST_F(GridTest, UsesMovingOriginWithoutTransformingRegisteredPointsAgain)
{
  for (int i = 0; i < 2; ++i) {
    grid.integrate({-2.05, -2.05, 0.5}, {{-0.55, -0.55, 0.3}, {-1.25, -1.25, 0.19}});
  }
  EXPECT_EQ(value(-0.55, -0.55), 100);
  EXPECT_EQ(value(-1.35, -1.35), 0);
  EXPECT_EQ(value(0.05, 0.05), -1);
}

TEST_F(GridTest, VotesOncePerFrameAndRemovesTransientObstacle)
{
  const std::vector<Point> duplicate(100, {1.05, 0.05, 0.0});
  grid.integrate(sensor, duplicate);
  EXPECT_EQ(value(1.05, 0.05), -1);
  grid.integrate(sensor, duplicate);
  EXPECT_EQ(value(1.05, 0.05), 100);
  repeat({{1.15, 0.05, -0.31}}, 20);
  EXPECT_EQ(value(1.05, 0.05), 0);
}

TEST_F(GridTest, RaysOverLowStepDoNotClearItOrUnseenGround)
{
  repeat({{1.05, 0.05, -0.11}});
  // At 1 m a ray to the floor 4 m away still passes above a 20 cm step.
  repeat({{4.05, 0.05, -0.31}, {0.05, 4.05, 0.45}}, 30);
  EXPECT_EQ(value(1.05, 0.05), 100);
  EXPECT_EQ(value(1.55, 0.05), -1);
  EXPECT_EQ(value(3.55, 0.05), 0);
  EXPECT_EQ(value(0.05, 1.05), -1);
  EXPECT_EQ(value(0.05, 4.05), 100);
}

TEST_F(GridTest, MovingSensorBuildsOneContinuousWallWithoutGhosts)
{
  // A side-looking sensor moves 4 m parallel to a wall. Only part of the
  // wall and the corresponding floor strip are visible in each scan.
  for (int step = -40; step <= 40; ++step) {
    const Point moving{step * 0.05, 0.05, 0.0};
    std::vector<Point> scan;
    for (int i = -10; i <= 10; ++i) {
      const double x = moving.x + i * 0.05;
      scan.push_back({x, 2.05, -0.11});
      scan.push_back({x, 1.05, -0.31});
      scan.push_back({x, -1.05, 2.0});
    }
    grid.integrate(moving, scan);
  }
  for (int i = -20; i < 20; ++i) {
    const double x = i * 0.1 + 0.05;
    EXPECT_EQ(value(x, 2.05), 100);
    EXPECT_EQ(value(x, 1.05), 0);
    EXPECT_EQ(value(x, 2.15), -1);
    EXPECT_EQ(value(x, -1.05), -1);
  }
  for (int y = 0; y < grid.size(); ++y) {
    for (int x = 0; x < grid.size(); ++x) {
      if (grid.data()[y * grid.size() + x] == 100) {
        EXPECT_EQ(y, 70);
      }
    }
  }
}

TEST_F(GridTest, ClipsRaysAtBoundaryWithoutWrappingRows)
{
  EXPECT_FALSE(grid.integrate({5.0, 0.05, 0}, {{4.0, 0.05, 0}}));
  EXPECT_TRUE(grid.clipped());
  for (int i = 0; i < 3; ++i) {
    grid.integrate({4.05, 0.05, 0}, {{5.05, 0.05, -0.31}});
  }
  EXPECT_TRUE(grid.clipped());
  EXPECT_EQ(value(4.95, 0.05), 0);
  EXPECT_EQ(value(-4.95, 0.15), -1);
}

TEST_F(GridTest, RejectsInvalidGridAndHeightParameters)
{
  Settings bad = settings;
  bad.resolution = 0;
  EXPECT_THROW(Projection{bad}, std::invalid_argument);
  bad = settings;
  bad.max_height = bad.min_height;
  EXPECT_THROW(Projection{bad}, std::invalid_argument);
  bad = settings;
  bad.resolution = 0.00001;
  EXPECT_THROW(Projection{bad}, std::invalid_argument);
}
}  // namespace
}  // namespace mid360_mapping

namespace mid360_mapping
{
TEST(LevelGuard, AcceptsYawDuringTiltedMountAndRejectsLift)
{
  LevelGuard guard(12.0, 0.08);
  const double pitch = -0.57;
  const double s = std::sin(pitch / 2), c = std::cos(pitch / 2);
  ASSERT_TRUE(guard.accept(0, 0, s, 0, c));
  // Rotate the tilted IMU by 180 degrees about world Z.
  EXPECT_TRUE(guard.accept(0, -s, 0, c, 0));
  EXPECT_TRUE(guard.accept(0, s, 0, -c, 0));
  EXPECT_FALSE(guard.accept(0, 0, 0, 0, 1));
  EXPECT_FALSE(guard.accept(0.18, 0, s, 0, c));
  for (int i = 0; i < 5; ++i) {
    EXPECT_FALSE(guard.accept(0, 0, s, 0, c));
  }
  EXPECT_TRUE(guard.accept(0, 0, s, 0, c));
  EXPECT_FALSE(guard.accept(0, 0, 0, 0, 0));
  EXPECT_FALSE(guard.accept(std::numeric_limits<double>::quiet_NaN(), 0, s, 0, c));
  EXPECT_THROW(LevelGuard(181.0, 0), std::invalid_argument);
}

TEST(PriorCloud, MatchesMapHeightAndCellBoundaries)
{
  PriorCloud prior(Settings{}, 3);
  const std::vector<Point> scan = {
    {-1.016, 0.01, -0.31}, {-0.995, 0.01, -0.31}, {-0.995, 0.01, -0.31},
    {2.1, 1.0, 1.2}, {0.001, 0.001, 0}, {3, 0, 6}};
  std::ostringstream out;
  std::vector<int8_t> grid(800 * 800, 0);
  prior.add({0, 0, 0}, scan);
  EXPECT_EQ(prior.write_pcd(out, grid), 0u);
  prior.add({0, 0, 0}, scan);
  ASSERT_EQ(prior.write_pcd(out, grid), 3u);
  EXPECT_TRUE(prior.full());
  const auto raw = out.str();
  const std::string marker = "DATA binary\n";
  const auto start = raw.find(marker);
  ASSERT_NE(start, std::string::npos);
  ASSERT_EQ(raw.size(), start + marker.size() + 9 * sizeof(float));
  float values[9];
  std::memcpy(values, raw.data() + start + marker.size(), sizeof(values));
  int floor_left = 0, floor_right = 0, tall = 0;
  for (int i = 0; i < 9; i += 3) {
    if (values[i] > 0) {
      ++tall;
      EXPECT_NEAR(values[i + 2], 1.51, 1e-5);
    } else {
      (values[i] < -1.0 ? floor_left : floor_right)++;
      EXPECT_NEAR(values[i + 2], 0.0, 1e-6);
    }
  }
  EXPECT_EQ(floor_left, 1);
  EXPECT_EQ(floor_right, 1);
  EXPECT_EQ(tall, 1);
}

TEST(PriorCloud, RejectsClearedObstacle)
{
  PriorCloud prior(Settings{});
  std::vector<int8_t> grid(800 * 800, 0);
  std::ostringstream out;
  for (int i = 0; i < 2; ++i) {
    prior.add({0, 0, 0}, {{1.01, 0.01, 0.0}});
  }
  EXPECT_EQ(prior.write_pcd(out, grid), 0u);
  grid[400 * 800 + 420] = 100;
  EXPECT_EQ(prior.write_pcd(out, grid), 1u);
}
}  // namespace mid360_mapping
