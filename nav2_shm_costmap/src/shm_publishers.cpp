// Copyright 2026 Maik Knof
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

#include "nav2_shm_costmap/shm_publishers.hpp"
#include "nav2_shm_costmap/node_interfaces.hpp"
#include <shm_nav_transport/message_traits.hpp>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include <pluginlib/class_list_macros.hpp>

namespace nav2_shm_costmap
{
ShmGridPublisher::ShmGridPublisher(bool raw_costs)
: raw_costs_(raw_costs) {}

void ShmGridPublisher::onInitialize()
{
  auto node = node_.lock();
  if (!node) {throw std::runtime_error("costmap node expired");}
  enabled_ = parameter(*node, name_ + ".enabled", true);
  const auto topic = parameter(*node, name_ + ".topic", std::string("costmap"));
  const auto rate = parameter(*node, name_ + ".publish_frequency", 5.0);
  const auto slots = parameter(*node, name_ + ".slot_count", std::int64_t{4});
  const auto capacity = parameter(*node, name_ + ".slot_size_bytes", std::int64_t{0});
  if (!std::isfinite(rate) || rate < 0 || slots <= 0 || slots > UINT32_MAX || capacity < 0) {
    throw std::invalid_argument("invalid exporter frequency or ring configuration");
  }
  if (rate > 0) {
    const auto maximum_period = std::chrono::duration<double>(
      std::chrono::steady_clock::duration::max()).count();
    if (!std::isfinite(1.0 / rate) || 1.0 / rate >= maximum_period) {
      throw std::invalid_argument("export period exceeds the steady clock's range");
    }
    period_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(1.0 / rate));
  }
  shm_transport::ShmPublisherOptions options;
  options.ring.slot_count = static_cast<std::uint32_t>(slots);
  options.ring.slot_size_bytes = static_cast<std::uint64_t>(capacity);
  options.ring.allow_resize = parameter(*node, name_ + ".allow_resize", true);
  options.ring.name_prefix = "ros2_shm_nav_export";
  options.qos = shm_transport::make_metadata_qos(true, true, 1);
  NodeInterfaces interfaces(*node);
  if (raw_costs_) {
    costmap_publisher_ = std::make_unique<shm_transport::ShmPublisher<
          shm_nav_transport_interfaces::msg::ShmCostmap>>(interfaces, topic, options);
  } else {
    map_publisher_ = std::make_unique<shm_transport::ShmPublisher<
          shm_nav_transport_interfaces::msg::ShmOccupancyGrid>>(interfaces, topic, options);
  }
  current_ = true;
}

void ShmGridPublisher::checkPlacement() const
{
  const auto & filters = *layered_costmap_->getFilters();
  if (filters.empty() || filters.back().get() != this) {
    throw std::logic_error("SHM exporter must be the last entry in the costmap filters list");
  }
}

void ShmGridPublisher::activate()
{
  checkPlacement();
  active_ = true;
  reset();
}
void ShmGridPublisher::deactivate() {active_ = false;}
void ShmGridPublisher::reset() {dirty_ = true; last_publish_ = {};}

void ShmGridPublisher::updateCosts(
  nav2_costmap_2d::Costmap2D & grid,
  int min_i, int min_j, int max_i, int max_j)
{
  if (!enabled_ || !active_) {return;}
  checkPlacement();
  dirty_ = dirty_ || (max_i > min_i && max_j > min_j);
  const auto now = std::chrono::steady_clock::now();
  if (!dirty_ || (last_publish_ != std::chrono::steady_clock::time_point{} &&
    now - last_publish_ < period_)) {return;}
  const auto width = grid.getSizeInCellsX();
  const auto height = grid.getSizeInCellsY();
  const auto size = static_cast<std::size_t>(width) * height;
  if (size == 0) {return;}
  std_msgs::msg::Header header;
  header.frame_id = layered_costmap_->getGlobalFrameID();
  header.stamp = clock_->now();
  geometry_msgs::msg::Pose origin;
  origin.position.x = grid.getOriginX();
  origin.position.y = grid.getOriginY();
  origin.orientation.w = 1.0;
  try {
    if (raw_costs_) {
      shm_nav_transport_interfaces::msg::ShmCostmap metadata;
      metadata.header = header;
      metadata.metadata.size_x = width;
      metadata.metadata.size_y = height;
      metadata.metadata.resolution = static_cast<float>(grid.getResolution());
      metadata.metadata.origin = origin;
      metadata.metadata.layer = "master";
      metadata.metadata.map_load_time = header.stamp;
      metadata.metadata.update_time = header.stamp;
      costmap_publisher_->publish(grid.getCharMap(), size, metadata);
    } else {
      shm_nav_transport_interfaces::msg::ShmOccupancyGrid metadata;
      metadata.header = header;
      metadata.info.width = width;
      metadata.info.height = height;
      metadata.info.resolution = static_cast<float>(grid.getResolution());
      metadata.info.origin = origin;
      metadata.info.map_load_time = header.stamp;
      translated_.resize(size);
      for (std::size_t i = 0; i < size; ++i) {
        const auto cost = grid.getCharMap()[i];
        translated_[i] = static_cast<std::uint8_t>(shm_nav_transport::cost_to_occupancy(cost));
      }
      map_publisher_->publish(translated_, metadata);
    }
    dirty_ = false;
    last_publish_ = now;
  } catch (const std::exception & error) {
    RCLCPP_WARN_THROTTLE(logger_, *clock_, 5000, "SHM costmap export failed: %s", error.what());
  }
}
}  // namespace nav2_shm_costmap
PLUGINLIB_EXPORT_CLASS(nav2_shm_costmap::ShmOccupancyGridPublisher, nav2_costmap_2d::Layer)
PLUGINLIB_EXPORT_CLASS(nav2_shm_costmap::ShmCostmapPublisher, nav2_costmap_2d::Layer)
