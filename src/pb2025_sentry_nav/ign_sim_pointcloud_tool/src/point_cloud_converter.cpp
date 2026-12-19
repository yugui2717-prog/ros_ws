// Copyright 2025 Lihan Chen
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "ign_sim_pointcloud_tool/point_cloud_converter.hpp"

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <vector>

#include "tf2/LinearMath/Quaternion.h"
#include "tf2/LinearMath/Transform.h"
#include "tf2/exceptions.h"

namespace ign_sim_pointcloud_tool
{
namespace
{
float readIntensity(
  const sensor_msgs::msg::PointCloud2 & msg, const sensor_msgs::msg::PointField * field,
  const size_t point_id)
{
  if (field == nullptr) {
    return 0.0F;
  }

  const std::uint8_t * data = msg.data.data() + point_id * msg.point_step + field->offset;

  switch (field->datatype) {
    case sensor_msgs::msg::PointField::INT8: {
      std::int8_t value;
      std::memcpy(&value, data, sizeof(value));
      return static_cast<float>(value);
    }
    case sensor_msgs::msg::PointField::UINT8: {
      std::uint8_t value;
      std::memcpy(&value, data, sizeof(value));
      return static_cast<float>(value);
    }
    case sensor_msgs::msg::PointField::INT16: {
      std::int16_t value;
      std::memcpy(&value, data, sizeof(value));
      return static_cast<float>(value);
    }
    case sensor_msgs::msg::PointField::UINT16: {
      std::uint16_t value;
      std::memcpy(&value, data, sizeof(value));
      return static_cast<float>(value);
    }
    case sensor_msgs::msg::PointField::INT32: {
      std::int32_t value;
      std::memcpy(&value, data, sizeof(value));
      return static_cast<float>(value);
    }
    case sensor_msgs::msg::PointField::UINT32: {
      std::uint32_t value;
      std::memcpy(&value, data, sizeof(value));
      return static_cast<float>(value);
    }
    case sensor_msgs::msg::PointField::FLOAT32: {
      float value;
      std::memcpy(&value, data, sizeof(value));
      return value;
    }
    case sensor_msgs::msg::PointField::FLOAT64: {
      double value;
      std::memcpy(&value, data, sizeof(value));
      return static_cast<float>(value);
    }
    default:
      return 0.0F;
  }
}
}  // namespace

PointCloudConverter::PointCloudConverter(const rclcpp::NodeOptions & options)
: rclcpp::Node("point_cloud_converter", options)
{
  this->declare_parameter<std::string>("pcd_topic", "livox/lidar");
  this->declare_parameter<int>("n_scan", 32);
  this->declare_parameter<int>("horizon_scan", 1875);
  this->declare_parameter<float>("ang_bottom", 7.0);
  this->declare_parameter<float>("ang_res_y", 1.0);
  this->declare_parameter<bool>("enabled", true);
  this->declare_parameter<std::string>("base_frame", "base_footprint");
  this->declare_parameter<std::vector<double>>("box_min", {-0.34, -0.34, -0.05});
  this->declare_parameter<std::vector<double>>("box_max", {0.34, 0.34, 0.75});

  pcd_topic_ = this->get_parameter("pcd_topic").as_string();
  n_scan_ = this->get_parameter("n_scan").as_int();
  horizon_scan_ = this->get_parameter("horizon_scan").as_int();
  ang_bottom_ = this->get_parameter("ang_bottom").as_double();
  ang_res_y_ = this->get_parameter("ang_res_y").as_double();
  self_filter_enabled_ = this->get_parameter("enabled").as_bool();
  base_frame_ = this->get_parameter("base_frame").as_string();

  const std::vector<double> box_min = this->get_parameter("box_min").as_double_array();
  const std::vector<double> box_max = this->get_parameter("box_max").as_double_array();
  if (box_min.size() != 3 || box_max.size() != 3) {
    throw std::invalid_argument("box_min and box_max must each contain 3 values");
  }
  for (size_t i = 0; i < 3; ++i) {
    if (box_min[i] >= box_max[i]) {
      throw std::invalid_argument("Each box_min value must be less than box_max");
    }
  }
  box_min_.setValue(box_min[0], box_min[1], box_min[2]);
  box_max_.setValue(box_max[0], box_max[1], box_max[2]);

  tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, this);

  pcd_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    pcd_topic_, 10, std::bind(&PointCloudConverter::lidarHandle, this, std::placeholders::_1));

  pcd_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
    "velodyne_points", rclcpp::SensorDataQoS());

  RCLCPP_INFO(this->get_logger(), "Listening to lidar topic: %s", pcd_topic_.c_str());
}

void PointCloudConverter::lidarHandle(const sensor_msgs::msg::PointCloud2::SharedPtr pc_msg)
{
  pcl::PointCloud<pcl::PointXYZ>::Ptr original_pc(new pcl::PointCloud<pcl::PointXYZ>());
  pcl::PointCloud<PointXYZIRT>::Ptr converted_pc(new pcl::PointCloud<PointXYZIRT>());

  pcl::fromROSMsg(*pc_msg, *original_pc);

  const sensor_msgs::msg::PointField * intensity_field = nullptr;
  for (const auto & field : pc_msg->fields) {
    if (field.name == "intensity") {
      intensity_field = &field;
      break;
    }
  }

  tf2::Transform base_from_lidar;
  bool transform_valid = false;
  if (self_filter_enabled_) {
    geometry_msgs::msg::TransformStamped transform;
    bool got_transform = false;
    try {
      transform = tf_buffer_->lookupTransform(
        base_frame_, pc_msg->header.frame_id, rclcpp::Time(pc_msg->header.stamp));
      got_transform = true;
    } catch (const tf2::TransformException &) {
      // The base<-lidar relation only comes from the fixed robot TF.  If the
      // cloud stamp is a little ahead of the TF cache, use the latest fixed
      // transform instead of failing open and letting body hits through.
      try {
        transform = tf_buffer_->lookupTransform(
          base_frame_, pc_msg->header.frame_id, tf2::TimePointZero);
        got_transform = true;
      } catch (const tf2::TransformException & ex) {
        ++tf_lookup_failures_;
        RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 5000,
          "Cannot transform '%s' to '%s' at cloud stamp or latest; fail-open, keeping "
          "points without body-box filtering: %s",
          pc_msg->header.frame_id.c_str(), base_frame_.c_str(), ex.what());
      }
    }
    if (got_transform) {
      const auto & translation = transform.transform.translation;
      const auto & rotation = transform.transform.rotation;
      base_from_lidar = tf2::Transform(
        tf2::Quaternion(rotation.x, rotation.y, rotation.z, rotation.w),
        tf2::Vector3(translation.x, translation.y, translation.z));
      transform_valid = true;
    }
  }

  total_input_ += original_pc->points.size();

  for (size_t point_id = 0; point_id < original_pc->points.size(); ++point_id) {
    const auto & old_point = original_pc->points[point_id];

    if (!std::isfinite(old_point.x) || !std::isfinite(old_point.y) || !std::isfinite(old_point.z)) {
      ++non_finite_removed_;
      continue;
    }

    if (transform_valid) {
      const tf2::Vector3 point_base =
        base_from_lidar(tf2::Vector3(old_point.x, old_point.y, old_point.z));
      if (
        point_base.x() >= box_min_.x() && point_base.x() <= box_max_.x() &&
        point_base.y() >= box_min_.y() && point_base.y() <= box_max_.y() &&
        point_base.z() >= box_min_.z() && point_base.z() <= box_max_.z()) {
        ++self_removed_;
        continue;
      }
    }

    float vertical_angle =
      std::atan2(old_point.z, std::sqrt(old_point.x * old_point.x + old_point.y * old_point.y)) *
      180 / M_PI;
    int row_id = static_cast<int>((vertical_angle + ang_bottom_) / ang_res_y_);

    if (row_id < 0 || row_id >= n_scan_) {
      ++ring_rejected_;
      continue;
    }

    PointXYZIRT new_point;
    new_point.x = old_point.x;
    new_point.y = old_point.y;
    new_point.z = old_point.z;
    new_point.intensity = readIntensity(*pc_msg, intensity_field, point_id);
    new_point.ring = row_id;

    // Use the original cloud index so removing self points cannot compress time.
    new_point.time = (point_id % horizon_scan_) * 0.1f / horizon_scan_;

    converted_pc->points.push_back(new_point);
    ++total_output_;
  }

  RCLCPP_INFO_THROTTLE(
    this->get_logger(), *this->get_clock(), 5000,
    "Cumulative points: input=%zu output=%zu removed=%zu "
    "(self_box=%zu non_finite=%zu out_of_fov=%zu tf_failures=%zu)",
    total_input_, total_output_, total_input_ - total_output_, self_removed_, non_finite_removed_,
    ring_rejected_, tf_lookup_failures_);

  publishPoints<PointXYZIRT>(converted_pc, *pc_msg);
}

template <typename T>
void PointCloudConverter::publishPoints(
  const typename pcl::PointCloud<T>::Ptr & new_pc, const sensor_msgs::msg::PointCloud2 & old_msg)
{
  new_pc->is_dense = false;

  sensor_msgs::msg::PointCloud2 pc_new_msg;
  pcl::toROSMsg(*new_pc, pc_new_msg);
  pc_new_msg.header = old_msg.header;

  pcd_pub_->publish(pc_new_msg);
}

}  // namespace ign_sim_pointcloud_tool

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(ign_sim_pointcloud_tool::PointCloudConverter)
