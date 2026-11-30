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

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav2_msgs/msg/costmap.hpp>
#include <shm_nav_transport_interfaces/msg/shm_costmap.hpp>
#include <shm_nav_transport_interfaces/msg/shm_occupancy_grid.hpp>

namespace shm_nav_transport
{
/// Nav2 visualization translation; raw transport values are unchanged.
std::int8_t cost_to_occupancy(std::uint8_t cost);

/// Validate dimensions, finite geometry, normalized orientation, and one byte per cell.
void validate_grid(
  const std_msgs::msg::Header & header, std::uint32_t width, std::uint32_t height,
  double resolution, const geometry_msgs::msg::Pose & origin, std::size_t size);

template<typename MessageT>
struct MessageTraits;

template<>
struct MessageTraits<nav_msgs::msg::OccupancyGrid>
{
  using Message = nav_msgs::msg::OccupancyGrid;
  using Metadata = shm_nav_transport_interfaces::msg::ShmOccupancyGrid;
  static Metadata encode(const Message & message);
  static std::unique_ptr<Message> decode(std::vector<std::uint8_t> data, const Metadata & metadata);
};

template<>
struct MessageTraits<nav2_msgs::msg::Costmap>
{
  using Message = nav2_msgs::msg::Costmap;
  using Metadata = shm_nav_transport_interfaces::msg::ShmCostmap;
  static Metadata encode(const Message & message);
  static std::unique_ptr<Message> decode(std::vector<std::uint8_t> data, const Metadata & metadata);
};
}  // namespace shm_nav_transport
