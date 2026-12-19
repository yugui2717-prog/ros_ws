// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <cstdint>
#include <vector>

namespace mid360_mapping
{
struct Point
{
  double x, y, z;
};

struct Settings
{
  double resolution = 0.05;
  double map_size = 40.0;
  double imu_height = 0.31;
  double min_height = 0.08;
  double max_height = 1.0;
  double min_range = 0.4;
  double max_range = 12.0;
};

class Projection
{
public:
  explicit Projection(const Settings & settings);

  // Both inputs are already in Point-LIO's gravity-aligned camera_init frame.
  bool integrate(const Point & sensor, const std::vector<Point> & points);
  int size() const { return size_; }
  double origin() const { return origin_; }
  const std::vector<int8_t> & data() const { return data_; }
  bool clipped() const { return clipped_; }

private:
  struct Cell
  {
    int x, y;
  };
  enum Observation : uint8_t { NONE, FREE, HIT };
  struct GroundRay
  {
    Cell from, to;
    int sector;
    double range;
  };

  Cell cell(double x, double y) const;
  bool inside(Cell p) const;
  void observe(Cell p, Observation observation);
  void trace(Cell from, Cell to);

  Settings settings_;
  int size_;
  double origin_;
  std::vector<int8_t> scores_, data_;
  std::vector<Observation> observations_;
  std::vector<int> touched_;
  std::vector<GroundRay> ground_rays_;
  bool clipped_ = false;
};
}  // namespace mid360_mapping
