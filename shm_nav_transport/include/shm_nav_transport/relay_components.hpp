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
#include <string>
#include <rclcpp/rclcpp.hpp>
#include "shm_nav_transport/shm_publisher.hpp"
#include "shm_nav_transport/shm_subscriber.hpp"

namespace shm_nav_transport
{
/// Bridge complete typed grids between standard ROS and shared-memory endpoints.
template<typename MessageT>
class GridRelay : public rclcpp::Node
{
public:
  GridRelay(
    const std::string & name, const std::string & default_topic,
    const rclcpp::NodeOptions & options);
  ~GridRelay() override;

private:
  std::unique_ptr<ShmPublisher<MessageT>> shm_publisher_;
  std::unique_ptr<ShmSubscriber<MessageT>> shm_subscriber_;
  typename rclcpp::Publisher<MessageT>::SharedPtr ros_publisher_;
  typename rclcpp::Subscription<MessageT>::SharedPtr ros_subscription_;
};

class ShmOccupancyGridRelayComponent : public GridRelay<nav_msgs::msg::OccupancyGrid>
{
public:
  explicit ShmOccupancyGridRelayComponent(const rclcpp::NodeOptions & options);
};
class ShmCostmapRelayComponent : public GridRelay<nav2_msgs::msg::Costmap>
{
public:
  explicit ShmCostmapRelayComponent(const rclcpp::NodeOptions & options);
};
}  // namespace shm_nav_transport
