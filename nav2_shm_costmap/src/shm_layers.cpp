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

#include "nav2_shm_costmap/shm_layers.hpp"
#include "nav2_shm_costmap/node_interfaces.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <type_traits>
#include <utility>
#include <pluginlib/class_list_macros.hpp>

namespace nav2_shm_costmap
{
ShmStaticLayer::ShmStaticLayer(bool raw_costs)
: raw_costs_(raw_costs) {}
ShmStaticLayer::~ShmStaticLayer() {unsubscribe();}

void ShmStaticLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {throw std::runtime_error("costmap node expired");}
  global_frame_ = layered_costmap_->getGlobalFrameID();
  std::string topic = raw_costs_ ? "costmap" : "map";
  if (!raw_costs_) {node->get_parameter_or("map_topic", topic, topic);}
  parameter(*node, name_ + ".map_topic", topic);
  getParameters();
  if (subscribe_to_updates_) {
    throw std::invalid_argument("SHM layers require subscribe_to_updates=false (full snapshots)");
  }
  // StaticLayer's merge path requires the master and layer grids to agree when fixed.
  if (node->has_parameter(name_ + ".resize_master") &&
    !node->get_parameter(name_ + ".resize_master").as_bool())
  {
    throw std::invalid_argument("SHM layers require resize_master=true");
  }
  metadata_reliable_ = parameter(*node, name_ + ".metadata_reliable", true);
  current_ = false;
  subscribe();
}

void ShmStaticLayer::subscribe()
{
  if (map_subscription_ || costmap_subscription_) {return;}
  auto node = node_.lock();
  if (!node) {throw std::runtime_error("costmap node expired");}
  NodeInterfaces interfaces(*node);
  shm_nav_transport::ShmSubscriberOptions options;
  options.qos = shm_transport::make_metadata_qos(
    metadata_reliable_, map_subscribe_transient_local_, 1);
  options.subscription_options.callback_group = callback_group_;
  if (raw_costs_) {
    costmap_subscription_ = std::make_unique<shm_nav_transport::ShmCostmapSubscriber>(
      interfaces, map_topic_, [this](nav2_msgs::msg::Costmap::UniquePtr message) {
        std::lock_guard<std::mutex> guard(pending_mutex_);
        pending_ = std::move(message);
      }, options);
  } else {
    map_subscription_ = std::make_unique<shm_nav_transport::ShmOccupancyGridSubscriber>(
      interfaces, map_topic_, [this](nav_msgs::msg::OccupancyGrid::UniquePtr message) {
        std::lock_guard<std::mutex> guard(pending_mutex_);
        pending_ = std::move(message);
      }, options);
  }
}

void ShmStaticLayer::unsubscribe()
{
  if (map_subscription_) {map_subscription_->close();}
  if (costmap_subscription_) {costmap_subscription_->close();}
  map_subscription_.reset();
  costmap_subscription_.reset();
  std::lock_guard<std::mutex> guard(pending_mutex_);
  pending_ = std::monostate{};
}

void ShmStaticLayer::activate()
{
  StaticLayer::activate();
  subscribe();
  reset();
}

void ShmStaticLayer::deactivate()
{
  unsubscribe();
  StaticLayer::deactivate();
}

void ShmStaticLayer::matchSize()
{
  std::lock_guard<mutex_t> guard(*getMutex());
  StaticLayer::matchSize();
  refresh_ = true;
}

bool ShmStaticLayer::acceptable(
  const std_msgs::msg::Header & header, const geometry_msgs::msg::Pose & origin)
{
  const auto & q = origin.orientation;
  if (std::abs(q.x) > 1e-6 || std::abs(q.y) > 1e-6 || std::abs(q.z) > 1e-6 ||
    std::abs(std::abs(q.w) - 1.0) > 1e-6 ||
    (!layered_costmap_->isRolling() && header.frame_id != global_frame_))
  {
    RCLCPP_WARN(logger_,
        "Rejected grid: origin must be axis-aligned; fixed grids need global frame");
    return false;
  }
  return true;
}

void ShmStaticLayer::applyGeometry(
  const std_msgs::msg::Header & header, const nav_msgs::msg::MapMetaData & info)
{
  auto same_geometry = [&info](const nav2_costmap_2d::Costmap2D & grid) {
      return grid.getSizeInCellsX() == info.width && grid.getSizeInCellsY() == info.height &&
             std::abs(grid.getResolution() - info.resolution) < 1e-5 &&
             std::abs(grid.getOriginX() - info.origin.position.x) < 1e-5 &&
             std::abs(grid.getOriginY() - info.origin.position.y) < 1e-5;
    };
  auto * master = layered_costmap_->getCostmap();
  if (!layered_costmap_->isRolling() &&
    (!same_geometry(*master) || !layered_costmap_->isSizeLocked()))
  {
    layered_costmap_->resizeMap(info.width, info.height, info.resolution,
      info.origin.position.x, info.origin.position.y, true);
  }
  if (!same_geometry(*this)) {
    resizeMap(info.width, info.height, info.resolution, info.origin.position.x,
        info.origin.position.y);
  }
  map_frame_ = header.frame_id;
  x_ = y_ = 0;
  width_ = info.width;
  height_ = info.height;
  map_received_ = true;
  has_updated_data_ = true;
  current_ = true;
}

void ShmStaticLayer::apply(const nav_msgs::msg::OccupancyGrid & message)
{
  processMap(message);
  map_received_ = true;
}

void ShmStaticLayer::apply(const nav2_msgs::msg::Costmap & message)
{
  nav_msgs::msg::MapMetaData info;
  info.width = message.metadata.size_x;
  info.height = message.metadata.size_y;
  info.resolution = message.metadata.resolution;
  info.origin = message.metadata.origin;
  applyGeometry(message.header, info);
  std::copy(message.data.begin(), message.data.end(), costmap_);
}

void ShmStaticLayer::updateBounds(
  double x, double y, double yaw, double * min_x,
  double * min_y, double * max_x, double * max_y)
{
  std::lock_guard<mutex_t> guard(*getMutex());
  Snapshot incoming;
  {
    std::lock_guard<std::mutex> pending_guard(pending_mutex_);
    incoming = std::move(pending_);
    pending_ = std::monostate{};
  }
  // A rejected frame must not replace the last accepted snapshot.
  bool accepted = false;
  std::visit([this, &accepted](const auto & message) {
      using T = std::decay_t<decltype(message)>;
      if constexpr (!std::is_same_v<T, std::monostate>) {
        if constexpr (std::is_same_v<T, nav_msgs::msg::OccupancyGrid::UniquePtr>) {
          accepted = acceptable(message->header, message->info.origin);
        } else {accepted = acceptable(message->header, message->metadata.origin);}
      }
    }, incoming);
  if (accepted) {latest_ = std::move(incoming); refresh_ = true;}
  if (refresh_) {
    std::visit([this](const auto & message) {
        if constexpr (!std::is_same_v<std::decay_t<decltype(message)>, std::monostate>) {
          apply(*message);
        }
      }, latest_);
    refresh_ = false;
  }
  StaticLayer::updateBounds(x, y, yaw, min_x, min_y, max_x, max_y);
  if (layered_costmap_->isRolling() && map_received_) {
    // Bounds are in the master's global frame even when the source grid is not.
    const auto * master = layered_costmap_->getCostmap();
    *min_x = std::min(*min_x, master->getOriginX());
    *min_y = std::min(*min_y, master->getOriginY());
    *max_x = std::max(*max_x,
      master->getOriginX() + master->getSizeInCellsX() * master->getResolution());
    *max_y = std::max(*max_y,
      master->getOriginY() + master->getSizeInCellsY() * master->getResolution());
  }
}
}  // namespace nav2_shm_costmap

PLUGINLIB_EXPORT_CLASS(nav2_shm_costmap::ShmOccupancyGridLayer, nav2_costmap_2d::Layer)
PLUGINLIB_EXPORT_CLASS(nav2_shm_costmap::ShmCostmapLayer, nav2_costmap_2d::Layer)
