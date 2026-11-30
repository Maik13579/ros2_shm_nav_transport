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

#include <chrono>
#include <memory>
#include <nav2_costmap_2d/layer.hpp>
#include <shm_transport/shm_publisher.hpp>
#include <shm_nav_transport_interfaces/msg/shm_costmap.hpp>
#include <shm_nav_transport_interfaces/msg/shm_occupancy_grid.hpp>

namespace nav2_shm_costmap
{
/// Read-only final filter exporting complete grids for visualization and tooling.
class ShmGridPublisher : public nav2_costmap_2d::Layer
{
public:
  explicit ShmGridPublisher(bool raw_costs);
  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  bool isClearable() override {return false;}
  void updateBounds(double, double, double, double *, double *, double *, double *) override {}
  void updateCosts(
    nav2_costmap_2d::Costmap2D & grid, int min_i, int min_j,
    int max_i, int max_j) override;

private:
  void checkPlacement() const;
  bool raw_costs_;
  bool active_{false};
  bool dirty_{true};
  std::chrono::steady_clock::duration period_{};
  std::chrono::steady_clock::time_point last_publish_{};
  std::vector<std::uint8_t> translated_;
  std::unique_ptr<shm_transport::ShmPublisher<
      shm_nav_transport_interfaces::msg::ShmCostmap>> costmap_publisher_;
  std::unique_ptr<shm_transport::ShmPublisher<
      shm_nav_transport_interfaces::msg::ShmOccupancyGrid>> map_publisher_;
};
class ShmOccupancyGridPublisher : public ShmGridPublisher
{
public:
  ShmOccupancyGridPublisher()
  : ShmGridPublisher(false) {}
};
class ShmCostmapPublisher : public ShmGridPublisher
{
public:
  ShmCostmapPublisher()
  : ShmGridPublisher(true) {}
};
}  // namespace nav2_shm_costmap
