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
#include <rviz_default_plugins/displays/map/map_display.hpp>
#include <shm_nav_transport/shm_subscriber.hpp>

namespace shm_nav_transport_rviz
{
/// Convert costs to RViz's occupancy-based cost palette, preserving grid geometry.
nav_msgs::msg::OccupancyGrid::SharedPtr costmap_for_display(const nav2_msgs::msg::Costmap & grid);

class ShmGridDisplay : public rviz_default_plugins::displays::MapDisplay
{
public:
  explicit ShmGridDisplay(bool raw_costs);
  ~ShmGridDisplay() override;
  void onInitialize() override;

protected:
  void subscribe() override;
  void unsubscribe() override;
  void updateTopic() override;

private:
  bool raw_costs_;
  std::unique_ptr<shm_nav_transport::ShmOccupancyGridSubscriber> map_subscription_;
  std::unique_ptr<shm_nav_transport::ShmCostmapSubscriber> costmap_subscription_;
};
class ShmOccupancyGridDisplay : public ShmGridDisplay
{
public:
  ShmOccupancyGridDisplay()
  : ShmGridDisplay(false) {}
};
class ShmCostmapDisplay : public ShmGridDisplay
{
public:
  ShmCostmapDisplay()
  : ShmGridDisplay(true) {}
};
}  // namespace shm_nav_transport_rviz
