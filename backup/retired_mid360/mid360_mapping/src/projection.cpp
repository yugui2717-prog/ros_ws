// SPDX-License-Identifier: Apache-2.0
#include "projection.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace mid360_mapping
{
namespace
{
bool finite(Point p) { return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z); }
}  // namespace

Projection::Projection(const Settings & s) : settings_(s)
{
  if (!(s.resolution > 0 && std::isfinite(s.resolution) && s.imu_height > 0 &&
        std::isfinite(s.imu_height) && s.min_height > 0 && s.max_height > s.min_height &&
        std::isfinite(s.max_height) && s.min_range >= 0 && s.max_range > s.min_range &&
        std::isfinite(s.max_range))) {
    throw std::invalid_argument("Invalid resolution, height or range limits");
  }
  const double cells = std::ceil(s.map_size / s.resolution);
  if (!(cells >= 2 && cells <= 4096)) {
    throw std::invalid_argument("Invalid grid size (2..4096 cells per side)");
  }
  size_ = static_cast<int>(cells);
  origin_ = -0.5 * size_ * s.resolution;
  scores_.resize(size_ * size_);
  observations_.resize(size_ * size_);
  data_.assign(size_ * size_, -1);
}

Projection::Cell Projection::cell(double x, double y) const
{
  return {
    static_cast<int>(std::floor((x - origin_) / settings_.resolution)),
    static_cast<int>(std::floor((y - origin_) / settings_.resolution))};
}

bool Projection::inside(Cell p) const { return p.x >= 0 && p.x < size_ && p.y >= 0 && p.y < size_; }

void Projection::observe(Cell p, Observation observation)
{
  if (!inside(p)) {
    clipped_ = true;
    return;
  }
  const int index = p.y * size_ + p.x;
  if (observations_[index] == NONE) {
    touched_.push_back(index);
  }
  // One vote per cell per frame. A return wins over a crossing ray.
  observations_[index] = std::max(observations_[index], observation);
}

void Projection::trace(Cell from, Cell to)
{
  const int dx = std::abs(to.x - from.x), dy = -std::abs(to.y - from.y);
  const int sx = from.x < to.x ? 1 : -1, sy = from.y < to.y ? 1 : -1;
  int error = dx + dy;
  while (from.x != to.x || from.y != to.y) {
    if (!inside(from)) {
      clipped_ = true;
      break;
    }
    observe(from, FREE);
    const int twice = 2 * error;
    if (twice >= dy) {
      error += dy;
      from.x += sx;
    }
    if (twice <= dx) {
      error += dx;
      from.y += sy;
    }
  }
}

bool Projection::integrate(const Point & sensor, const std::vector<Point> & points)
{
  const auto & s = settings_;
  clipped_ = false;
  if (
    !finite(sensor) || sensor.x < origin_ || sensor.x >= -origin_ || sensor.y < origin_ ||
    sensor.y >= -origin_) {
    clipped_ = true;
    return false;
  }

  const Cell start = cell(sensor.x, sensor.y);
  constexpr double pi = 3.14159265358979323846;
  constexpr int sectors = 720;
  std::array<double, sectors> nearest;
  nearest.fill(std::numeric_limits<double>::infinity());
  ground_rays_.clear();
  for (const Point & p : points) {
    if (!finite(p)) {
      continue;
    }
    const double height = p.z - sensor.z + s.imu_height;
    if (height < -s.min_height || height > s.max_height) {
      continue;
    }
    const double dx = p.x - sensor.x, dy = p.y - sensor.y;
    const double range = std::hypot(dx, dy);
    if (range < s.min_range || range > s.max_range || range == 0) {
      continue;
    }
    // Clamp off-grid endpoints before converting to integer coordinates.
    const auto along_ray = [&](double fraction) {
      const double t = std::min(fraction, 2.0 * s.map_size / range);
      return t == 1.0 ? cell(p.x, p.y) : cell(sensor.x + dx * t, sensor.y + dy * t);
    };
    const Cell end = along_ray(1.0);
    const int bin = static_cast<int>(std::round(std::atan2(dy, dx) * sectors / (2 * pi)));
    const int sector = (bin + sectors) % sectors;
    if (height >= s.min_height) {
      observe(end, HIT);
      nearest[sector] = std::min(nearest[sector], range);
      continue;
    }

    // A beam above a low step cannot prove that the floor beneath it is free.
    // Start clearing where the descending ray crosses the minimum height.
    // For a close floor return, bridge the sensor's near-range blind zone.
    const double t =
      s.imu_height <= s.min_height ? 0.0 : (s.imu_height - s.min_height) / (s.imu_height - height);
    const Cell from = t * range <= s.min_range ? start : along_ray(t);
    ground_rays_.push_back({from, end, sector, range});
  }
  for (const auto & ray : ground_rays_) {
    if (ray.range < nearest[ray.sector]) {
      trace(ray.from, ray.to);
      observe(ray.to, FREE);
    }
  }
  if (!touched_.empty()) {
    observe(start, FREE);
  }

  // Bounded evidence keeps a single reflection out of the map and lets
  // repeated clear observations remove a previously occupied cell.
  for (int index : touched_) {
    const int delta = observations_[index] == HIT ? 3 : -1;
    const int score = std::clamp(scores_[index] + delta, -6, 12);
    scores_[index] = static_cast<int8_t>(score);
    data_[index] = score >= 4 ? 100 : score <= -2 ? 0 : -1;
    observations_[index] = NONE;
  }
  const bool updated = !touched_.empty();
  touched_.clear();
  return updated;
}
}  // namespace mid360_mapping
