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

#pragma once

#include <memory>
#include <mutex>
#include <variant>
#include <nav2_costmap_2d/static_layer.hpp>
#include <shm_nav_transport/shm_subscriber.hpp>

namespace nav2_shm_costmap
{
/// StaticLayer behavior with complete, owned snapshots supplied through SHM.
class ShmStaticLayer : public nav2_costmap_2d::StaticLayer
{
public:
  explicit ShmStaticLayer(bool raw_costs);
  ~ShmStaticLayer() override;
  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void matchSize() override;
  void updateBounds(
    double x, double y, double yaw, double * min_x,
    double * min_y, double * max_x, double * max_y) override;

private:
  using Snapshot = std::variant<std::monostate,
      nav_msgs::msg::OccupancyGrid::UniquePtr, nav2_msgs::msg::Costmap::UniquePtr>;
  void subscribe();
  void unsubscribe();
  void apply(const nav_msgs::msg::OccupancyGrid & message);
  void apply(const nav2_msgs::msg::Costmap & message);
  void applyGeometry(
    const std_msgs::msg::Header & header,
    const nav_msgs::msg::MapMetaData & info);
  bool acceptable(const std_msgs::msg::Header & header, const geometry_msgs::msg::Pose & origin);
  bool raw_costs_;
  bool metadata_reliable_{true};
  bool refresh_{false};
  std::mutex pending_mutex_;
  Snapshot pending_;
  Snapshot latest_;
  std::unique_ptr<shm_nav_transport::ShmOccupancyGridSubscriber> map_subscription_;
  std::unique_ptr<shm_nav_transport::ShmCostmapSubscriber> costmap_subscription_;
};

class ShmOccupancyGridLayer : public ShmStaticLayer
{
public:
  ShmOccupancyGridLayer()
  : ShmStaticLayer(false) {}
};
class ShmCostmapLayer : public ShmStaticLayer
{
public:
  ShmCostmapLayer()
  : ShmStaticLayer(true) {}
};
}  // namespace nav2_shm_costmap
