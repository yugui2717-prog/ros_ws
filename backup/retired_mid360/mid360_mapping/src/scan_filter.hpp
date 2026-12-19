// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstddef>
#include <cstdint>
#include <iosfwd>
#include <unordered_map>

#include "projection.hpp"

namespace mid360_mapping
{
// A yaw rotation of the gimbal does not change gravity in IMU coordinates.
class LevelGuard
{
public:
  LevelGuard(double max_tilt_deg, double max_z_change);
  bool accept(double z, double xq, double yq, double zq, double wq);

private:
  double min_cos_, max_z_change_;
  Point reference_{};
  bool initialized_ = false;
  int settling_ = 0;
};

class PriorCloud
{
public:
  // Keep a bounded, decimated 3-D map, including surfaces above the 2-D slice.
  explicit PriorCloud(const Settings & settings, size_t capacity = 1000000);
  void add(Point sensor, const std::vector<Point> & points);
  bool full() const { return voxels_.size() >= capacity_; }
  size_t write_pcd(std::ostream & stream, const std::vector<int8_t> & grid) const;

private:
  struct Sample
  {
    Point mean{};
    uint32_t count = 0;
    uint64_t last_scan = 0;
  };
  Settings settings_;
  size_t capacity_;
  uint64_t scan_ = 0;
  std::unordered_map<uint64_t, Sample> voxels_;
};
}  // namespace mid360_mapping
