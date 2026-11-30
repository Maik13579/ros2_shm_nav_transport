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

#include "shm_nav_transport/message_traits.hpp"

#include <cmath>
#include <cstring>
#include <stdexcept>
#include <utility>

namespace shm_nav_transport
{
std::int8_t cost_to_occupancy(std::uint8_t cost)
{
  if (cost == 255) {return -1;}
  if (cost == 254) {return 100;}
  if (cost == 253) {return 99;}
  if (cost == 0) {return 0;}
  return static_cast<std::int8_t>(1 + (97 * (cost - 1)) / 251);
}

void validate_grid(
  const std_msgs::msg::Header & header, std::uint32_t width, std::uint32_t height,
  double resolution, const geometry_msgs::msg::Pose & origin, std::size_t size)
{
  const auto & p = origin.position;
  const auto & q = origin.orientation;
  const double norm = q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  if (header.frame_id.empty() || width == 0 || height == 0 ||
    static_cast<std::uint64_t>(width) * height != size ||
    !std::isfinite(resolution) || resolution <= 0.0 ||
    !std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
    !std::isfinite(p.x + width * resolution) ||
    !std::isfinite(p.y + height * resolution) ||
    !std::isfinite(norm) || std::abs(norm - 1.0) > 1e-5)
  {
    throw std::invalid_argument("invalid grid geometry, frame, or cell count");
  }
}

MessageTraits<nav_msgs::msg::OccupancyGrid>::Metadata
MessageTraits<nav_msgs::msg::OccupancyGrid>::encode(const Message & message)
{
  validate_grid(message.header, message.info.width, message.info.height,
    message.info.resolution, message.info.origin, message.data.size());
  for (auto value : message.data) {
    if (value < -1 || value > 100) {throw std::invalid_argument("occupancy must be -1 or 0..100");}
  }
  Metadata result;
  result.header = message.header;
  result.info = message.info;
  return result;
}

std::unique_ptr<nav_msgs::msg::OccupancyGrid>
MessageTraits<nav_msgs::msg::OccupancyGrid>::decode(
  std::vector<std::uint8_t> data, const Metadata & metadata)
{
  auto result = std::make_unique<Message>();
  result->header = metadata.header;
  result->info = metadata.info;
  result->data.resize(data.size());
  if (!data.empty()) {std::memcpy(result->data.data(), data.data(), data.size());}
  encode(*result);
  return result;
}

MessageTraits<nav2_msgs::msg::Costmap>::Metadata
MessageTraits<nav2_msgs::msg::Costmap>::encode(const Message & message)
{
  validate_grid(message.header, message.metadata.size_x, message.metadata.size_y,
    message.metadata.resolution, message.metadata.origin, message.data.size());
  Metadata result;
  result.header = message.header;
  result.metadata = message.metadata;
  return result;
}

std::unique_ptr<nav2_msgs::msg::Costmap>
MessageTraits<nav2_msgs::msg::Costmap>::decode(
  std::vector<std::uint8_t> data, const Metadata & metadata)
{
  auto result = std::make_unique<Message>();
  result->header = metadata.header;
  result->metadata = metadata.metadata;
  result->data = std::move(data);
  encode(*result);
  return result;
}
}  // namespace shm_nav_transport
