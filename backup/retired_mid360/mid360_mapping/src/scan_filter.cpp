// SPDX-License-Identifier: Apache-2.0
#include "scan_filter.hpp"

#include <algorithm>
#include <cmath>
#include <ostream>
#include <stdexcept>

namespace mid360_mapping
{
LevelGuard::LevelGuard(double max_tilt_deg, double max_z_change)
: min_cos_(max_tilt_deg == 0 ? -1.0 : std::cos(max_tilt_deg * std::acos(-1.0) / 180.0)),
  max_z_change_(max_z_change)
{
  if (!(max_tilt_deg >= 0 && max_tilt_deg <= 180 &&
        std::isfinite(max_z_change) && max_z_change >= 0)) {
    throw std::invalid_argument("Invalid tilt or height limit");
  }
}

bool LevelGuard::accept(double z, double xq, double yq, double zq, double wq)
{
  const double norm = xq * xq + yq * yq + zq * zq + wq * wq;
  if (!std::isfinite(z) || !std::isfinite(norm) || norm < 1e-8 ||
      (max_z_change_ > 0 && std::abs(z) > max_z_change_)) {
    settling_ = 5;
    return false;
  }
  // Third row of R(world <- imu) = up vector expressed in the IMU.
  const Point up{
    2 * (xq * zq - wq * yq) / norm, 2 * (yq * zq + wq * xq) / norm,
    1 - 2 * (xq * xq + yq * yq) / norm};
  if (!initialized_) {
    reference_ = up;
    initialized_ = true;
  }
  if (reference_.x * up.x + reference_.y * up.y + reference_.z * up.z < min_cos_ - 1e-9) {
    settling_ = 5;
    return false;
  }
  if (settling_ > 0) {
    --settling_;
    return false;
  }
  return true;
}

PriorCloud::PriorCloud(const Settings & settings, size_t capacity)
: settings_(settings), capacity_(capacity)
{
}

void PriorCloud::add(Point sensor, const std::vector<Point> & points)
{
  ++scan_;
  const auto & s = settings_;
  // Match the grid's cell edges exactly. A centroid spanning two XY cells
  // could otherwise land on the free side of a wall.
  const auto cells = static_cast<uint64_t>(std::ceil(s.map_size / s.resolution));
  const double half = 0.5 * cells * s.resolution;
  for (Point p : points) {
    const double range = std::hypot(p.x - sensor.x, p.y - sensor.y);
    p.z += s.imu_height;
    if (!(range >= s.min_range && range <= s.max_range &&
          std::abs(p.x) < half && std::abs(p.y) < half && p.z >= -0.1 && p.z <= 5.0)) {
      continue;
    }
    const auto ix = static_cast<uint64_t>((p.x + half) / s.resolution);
    const auto iy = static_cast<uint64_t>((p.y + half) / s.resolution);
    if (ix >= cells || iy >= cells) {
      continue;
    }
    const auto iz = static_cast<uint64_t>((p.z + 0.1) / 0.08);
    const auto index = (iz * cells + iy) * cells + ix;
    if (full() && voxels_.find(index) == voxels_.end()) {
      continue;
    }
    auto & sample = voxels_[index];
    if (sample.last_scan == scan_) {
      continue;
    }
    sample.last_scan = scan_;
    ++sample.count;
    sample.mean.x += (p.x - sample.mean.x) / sample.count;
    sample.mean.y += (p.y - sample.mean.y) / sample.count;
    sample.mean.z += (p.z - sample.mean.z) / sample.count;
  }
}

size_t PriorCloud::write_pcd(std::ostream & stream, const std::vector<int8_t> & grid) const
{
  const auto cells = static_cast<size_t>(std::ceil(settings_.map_size / settings_.resolution));
  if (grid.size() != cells * cells || grid.empty()) {
    throw std::invalid_argument("The prior and occupancy grid must have the same bounds");
  }
  // A person walking through a cell may leave many returns before the floor
  // is seen again. Drop cleared obstacles from the localization prior too.
  const auto keep = [&](const auto & entry) {
    const auto & sample = entry.second;
    const auto z = sample.mean.z;
    return sample.count >= 2 && (z < settings_.min_height || z > settings_.max_height ||
           grid[entry.first % grid.size()] == 100);
  };
  const size_t count = std::count_if(voxels_.begin(), voxels_.end(), keep);
  if (!count) {
    return 0;
  }
  stream << "# .PCD v0.7 - Point Cloud Data file format\n"
         << "VERSION 0.7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
         << "WIDTH " << count << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
         << "POINTS " << count << "\nDATA binary\n";
  for (const auto & entry : voxels_) {
    if (keep(entry)) {
      const auto & p = entry.second.mean;
      const float xyz[] = {float(p.x), float(p.y), float(p.z)};
      stream.write(reinterpret_cast<const char *>(xyz), sizeof(xyz));
    }
  }
  return count;
}
}  // namespace mid360_mapping
