// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <chrono>
#include <filesystem>
#include <fstream>
#include <memory>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "message_filters/subscriber.h"
#include "message_filters/time_synchronizer.h"
#include "nav2_map_server/map_io.hpp"
#include "nav2_msgs/srv/save_map.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "projection.hpp"
#include "rclcpp/rclcpp.hpp"
#include "scan_filter.hpp"
#include "sensor_msgs/point_cloud2_iterator.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

namespace mid360_mapping
{
using Cloud = sensor_msgs::msg::PointCloud2;
using Odom = nav_msgs::msg::Odometry;
using Map = nav_msgs::msg::OccupancyGrid;
using SaveMap = nav2_msgs::srv::SaveMap;

class GridNode : public rclcpp::Node
{
public:
  GridNode()
  : Node("mid360_grid"),
    settings_(read_settings()),
    projection_(settings_),
    level_(declare_parameter("max_tilt_deg", 12.0), declare_parameter("max_z_change", 0.08)),
    prior_(settings_),
    tf_(this),
    clouds_(this, "cloud_registered", rmw_qos_profile_sensor_data),
    poses_(this, "aft_mapped_to_init", rmw_qos_profile_sensor_data),
    sync_(clouds_, poses_, 10)
  {
    // Point-LIO has already aligned gravity. Only shift the vertical origin.
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = now();
    transform.header.frame_id = "map";
    transform.child_frame_id = "camera_init";
    transform.transform.translation.z = settings_.imu_height;
    transform.transform.rotation.w = 1.0;
    tf_.sendTransform(transform);

    map_.header.frame_id = transform.header.frame_id;
    map_.info.resolution = settings_.resolution;
    map_.info.width = map_.info.height = projection_.size();
    map_.info.origin.position.x = map_.info.origin.position.y = projection_.origin();
    map_.info.origin.orientation.w = 1.0;
    publisher_ = create_publisher<Map>("map", rclcpp::QoS(1).reliable().transient_local());
    save_ = create_service<SaveMap>(
      "~/save_map", [this](SaveMap::Request::SharedPtr req, SaveMap::Response::SharedPtr res) {
        try {
          save_snapshot(*req);
          res->result = true;
        } catch (const std::exception & ex) {
          RCLCPP_ERROR(get_logger(), "Save failed: %s", ex.what());
          res->result = false;
        }
      });
    sync_.registerCallback(&GridNode::on_scan, this);
    timer_ = create_wall_timer(std::chrono::milliseconds(500), [this]() {
      if (dirty_) {
        map_.data = projection_.data();
        publisher_->publish(map_);
        dirty_ = false;
      } else if (std::chrono::steady_clock::now() - last_update_ > std::chrono::seconds(10)) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 10000,
          "No usable scans for 10 s. Check /livox/lidar, /livox/imu, Point-LIO and height limits.");
      }
    });
    RCLCPP_INFO(
      get_logger(), "Waiting for synchronized Point-LIO clouds and poses. Keep the MID360 still.");
  }

private:
  void save_snapshot(const SaveMap::Request & req)
  {
    namespace fs = std::filesystem;
    const fs::path prefix(req.map_url);
    if (!started_) {
      throw std::runtime_error("Wait for Mapping started before saving");
    }
    if (!prefix.is_absolute() || prefix.filename() != "map" ||
        req.image_format != "pgm" || req.map_mode != "trinary" ||
        req.map_topic != publisher_->get_topic_name() ||
        !(req.free_thresh > 0 && req.free_thresh < req.occupied_thresh &&
          req.occupied_thresh < 1)) {
      throw std::invalid_argument("Use save_map with an absolute path to a new directory");
    }
    // Serialize the grid and prior from the same scan in this single-threaded node.
    // Require a new directory so no previous map or scans.pcd can be overwritten.
    if (!fs::create_directory(prefix.parent_path())) {
      throw std::runtime_error("Output directory already exists");
    }
    nav2_map_server::SaveParameters params;
    params.map_file_name = prefix.string();
    params.image_format = req.image_format;
    params.free_thresh = req.free_thresh;
    params.occupied_thresh = req.occupied_thresh;
    map_.data = projection_.data();
    if (!nav2_map_server::saveMapToFile(map_, params)) {
      throw std::runtime_error("Nav2 failed to write the occupancy grid");
    }
    const auto partial = prefix.string() + ".pcd.partial";
    std::ofstream stream;
    stream.exceptions(std::ios::failbit | std::ios::badbit);
    stream.open(partial, std::ios::binary);
    const auto count = prior_.write_pcd(stream, map_.data);
    stream.close();
    if (!count) {
      fs::remove(partial);
      throw std::runtime_error("Grid saved, no repeat observations for a PCD yet");
    }
    fs::rename(partial, prefix.string() + ".pcd");
    RCLCPP_INFO(get_logger(), "Saved occupancy grid and %zu XYZ points in map frame", count);
  }

  Settings read_settings()
  {
    Settings s;
    s.resolution = declare_parameter("resolution", s.resolution);
    s.map_size = declare_parameter("map_size", s.map_size);
    s.imu_height = declare_parameter("imu_height", s.imu_height);
    s.min_height = declare_parameter("min_height", s.min_height);
    s.max_height = declare_parameter("max_height", s.max_height);
    s.min_range = declare_parameter("min_range", s.min_range);
    s.max_range = declare_parameter("max_range", s.max_range);
    return s;
  }

  void on_scan(const Cloud::ConstSharedPtr & cloud, const Odom::ConstSharedPtr & pose)
  {
    if (cloud->header.frame_id != "camera_init" || pose->header.frame_id != "camera_init") {
      RCLCPP_ERROR_THROTTLE(
        get_logger(), *get_clock(), 5000, "Expected both inputs in camera_init. Skipping frame.");
      return;
    }
    // Point-LIO publishes unorganized float32 XYZ clouds with padded points.
    const auto has_float = [&cloud](const char * name) {
      return std::any_of(cloud->fields.begin(), cloud->fields.end(), [&](const auto & field) {
        return field.name == name && field.datatype == sensor_msgs::msg::PointField::FLOAT32 &&
               field.offset + sizeof(float) <= cloud->point_step;
      });
    };
    if (
      cloud->data.empty() || cloud->height != 1 ||
      cloud->data.size() != static_cast<size_t>(cloud->width) * cloud->point_step ||
      !has_float("x") || !has_float("y") || !has_float("z")) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "Invalid Point-LIO XYZ cloud");
      return;
    }

    const auto & p = pose->pose.pose.position;
    const auto & q = pose->pose.pose.orientation;
    if (!level_.accept(p.z, q.x, q.y, q.z, q.w)) {
      if (!paused_) {
        RCLCPP_WARN(get_logger(), "Mapping paused: tilt or IMU height changed. Return to level ground.");
      }
      paused_ = true;
      last_update_ = std::chrono::steady_clock::now();
      return;
    }
    if (paused_) {
      RCLCPP_INFO(get_logger(), "Level again. Resuming mapping.");
      paused_ = false;
    }
    points_.clear();
    sensor_msgs::PointCloud2ConstIterator<float> x(*cloud, "x"), y(*cloud, "y"), z(*cloud, "z");
    for (; x != x.end(); ++x, ++y, ++z) {
      points_.push_back({*x, *y, *z});
    }
    const bool updated = projection_.integrate({p.x, p.y, p.z}, points_);
    if (projection_.clipped()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Observations outside the grid. Check Point-LIO or restart with a larger map_size.");
    }
    if (updated) {
      prior_.add({p.x, p.y, p.z}, points_);
      if (prior_.full()) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 10000, "3D voxel limit reached. PCD coverage is partial.");
      }
      if (!started_) {
        map_.info.map_load_time = cloud->header.stamp;
        started_ = true;
        RCLCPP_INFO(
          get_logger(), "Mapping started: %d x %d at %.3f m/cell, obstacle heights %.2f..%.2f m",
          projection_.size(), projection_.size(), settings_.resolution, settings_.min_height,
          settings_.max_height);
      }
      map_.header.stamp = cloud->header.stamp;
      last_update_ = std::chrono::steady_clock::now();
      dirty_ = true;
    }
  }

  Settings settings_;
  Projection projection_;
  LevelGuard level_;
  PriorCloud prior_;
  rclcpp::Service<SaveMap>::SharedPtr save_;
  tf2_ros::StaticTransformBroadcaster tf_;
  message_filters::Subscriber<Cloud> clouds_;
  message_filters::Subscriber<Odom> poses_;
  message_filters::TimeSynchronizer<Cloud, Odom> sync_;
  rclcpp::Publisher<Map>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<Point> points_;
  Map map_;
  std::chrono::steady_clock::time_point last_update_ = std::chrono::steady_clock::now();
  bool dirty_ = false;
  bool started_ = false;
  bool paused_ = false;
};
}  // namespace mid360_mapping

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<mid360_mapping::GridNode>());
  rclcpp::shutdown();
  return 0;
}
