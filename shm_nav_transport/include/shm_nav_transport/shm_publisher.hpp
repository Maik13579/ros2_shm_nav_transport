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

#include <string>
#include <utility>
#include <shm_transport/shm_publisher.hpp>
#include "shm_nav_transport/message_traits.hpp"

namespace shm_nav_transport
{
struct ShmPublisherOptions : shm_transport::ShmPublisherOptions
{
  ShmPublisherOptions()
  {
    ring.name_prefix = "ros2_shm_nav";
    qos = shm_transport::make_metadata_qos(true, true, 1);
  }
};

/// Publish complete grid metadata and its cell bytes as one identified snapshot.
template<typename MessageT>
class ShmPublisher
{
public:
  using Traits = MessageTraits<MessageT>;
  using Metadata = typename Traits::Metadata;
  template<typename NodeT>
  ShmPublisher(NodeT & node, const std::string & topic, ShmPublisherOptions options = {})
  : transport_(node, topic, std::move(options)) {}

  auto publish(const MessageT & message)
  {
    auto metadata = Traits::encode(message);
    return transport_.publish(reinterpret_cast<const std::uint8_t *>(message.data.data()),
             message.data.size(), std::move(metadata));
  }
  void close() {transport_.close();}
  auto metadata_publisher() const {return transport_.metadata_publisher();}
  auto metadata_topic() const {return transport_.metadata_topic();}
  auto shm_name() const {return transport_.shm_name();}
  auto slot_count() const {return transport_.slot_count();}
  auto slot_size() const {return transport_.slot_size();}
  auto total_size() const {return transport_.total_size();}

private:
  shm_transport::ShmPublisher<Metadata> transport_;
};
using ShmOccupancyGridPublisher = ShmPublisher<nav_msgs::msg::OccupancyGrid>;
using ShmCostmapPublisher = ShmPublisher<nav2_msgs::msg::Costmap>;
}  // namespace shm_nav_transport
