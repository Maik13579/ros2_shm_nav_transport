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

#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <shm_transport/shm_subscriber.hpp>
#include "shm_nav_transport/message_traits.hpp"

namespace shm_nav_transport
{
struct ShmSubscriberOptions : shm_transport::ShmSubscriberOptions
{
  ShmSubscriberOptions() {qos = shm_transport::make_metadata_qos(true, true, 1);}
};

/// Reconstruct an owned grid after descriptor and geometry validation.
template<typename MessageT>
class ShmSubscriber
{
public:
  using Traits = MessageTraits<MessageT>;
  using Metadata = typename Traits::Metadata;
  using Callback = std::function<void(std::unique_ptr<MessageT>)>;
  template<typename NodeT>
  ShmSubscriber(
    NodeT & node, const std::string & topic, Callback callback,
    ShmSubscriberOptions options = {})
  {
    if (!callback) {throw std::invalid_argument("callback must not be empty");}
    transport_ = std::make_unique<shm_transport::ShmSubscriber<Metadata>>(
      node, topic,
      [callback = std::move(callback), logger = node.get_logger()](
        std::vector<std::uint8_t> data, typename Metadata::ConstSharedPtr metadata) {
        std::unique_ptr<MessageT> message;
        try {
          message = Traits::decode(std::move(data), *metadata);
        } catch (const std::invalid_argument & error) {
          RCLCPP_WARN(logger, "Rejected grid snapshot: %s", error.what());
          return;
        }
        callback(std::move(message));
      }, std::move(options));
  }
  void close() {transport_->close();}
  auto subscription() const {return transport_->subscription();}
  auto metadata_topic() const {return transport_->metadata_topic();}

private:
  std::unique_ptr<shm_transport::ShmSubscriber<Metadata>> transport_;
};
using ShmOccupancyGridSubscriber = ShmSubscriber<nav_msgs::msg::OccupancyGrid>;
using ShmCostmapSubscriber = ShmSubscriber<nav2_msgs::msg::Costmap>;
}  // namespace shm_nav_transport
