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

#include "shm_nav_transport/relay_components.hpp"

#include <cstdint>
#include <stdexcept>
#include <utility>
#include <rclcpp_components/register_node_macro.hpp>

namespace shm_nav_transport
{
namespace
{
rclcpp::QoS declare_qos(rclcpp::Node & node, const std::string & prefix)
{
  const auto reliable = node.declare_parameter(prefix + ".reliable", true);
  const auto transient = node.declare_parameter(prefix + ".transient_local", true);
  const auto depth = node.declare_parameter<std::int64_t>(prefix + ".depth", 1);
  if (depth <= 0) {throw std::invalid_argument("QoS depth must be positive");}
  return shm_transport::make_metadata_qos(reliable, transient, static_cast<std::size_t>(depth));
}
}  // namespace

template<typename MessageT>
GridRelay<MessageT>::GridRelay(
  const std::string & name, const std::string & default_topic,
  const rclcpp::NodeOptions & options)
: Node(name, options)
{
  const auto direction = declare_parameter<std::string>("common.direction", "ros_to_shm");
  const auto input = declare_parameter<std::string>("common.input_topic", default_topic);
  auto output = declare_parameter<std::string>("common.output_topic", "");
  if (direction != "ros_to_shm" && direction != "shm_to_ros") {
    throw std::invalid_argument("common.direction must be ros_to_shm or shm_to_ros");
  }
  if (output.empty()) {output = direction == "ros_to_shm" ? input : default_topic + "_ros";}
  const auto ros_qos = declare_qos(*this, "ros_qos");
  const auto shm_qos = declare_qos(*this, "shm_qos");
  if (direction == "ros_to_shm") {
    const auto slots = declare_parameter<std::int64_t>("shm.slot_count", 8);
    const auto capacity = declare_parameter<std::int64_t>("shm.slot_size_bytes", 0);
    if (slots <= 0 || slots > UINT32_MAX || capacity < 0) {
      throw std::invalid_argument("invalid relay ring configuration");
    }
    ShmPublisherOptions publisher_options;
    publisher_options.ring.slot_count = static_cast<std::uint32_t>(slots);
    publisher_options.ring.slot_size_bytes = static_cast<std::uint64_t>(capacity);
    publisher_options.ring.allow_resize = declare_parameter("shm.allow_resize", true);
    publisher_options.ring.name_prefix = declare_parameter<std::string>(
      "shm.name_prefix", "ros2_shm_nav_relay");
    publisher_options.qos = shm_qos;
    shm_publisher_ = std::make_unique<ShmPublisher<MessageT>>(*this, output, publisher_options);
    ros_subscription_ = create_subscription<MessageT>(input, ros_qos,
        [this](typename MessageT::ConstSharedPtr message) {
          try {
            shm_publisher_->publish(*message);
          } catch (const std::exception & error) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
            "Grid relay rejected publication: %s", error.what());
          }
      });
  } else {
    ros_publisher_ = create_publisher<MessageT>(output, ros_qos);
    ShmSubscriberOptions subscriber_options;
    subscriber_options.qos = shm_qos;
    shm_subscriber_ = std::make_unique<ShmSubscriber<MessageT>>(*this, input,
        [publisher = ros_publisher_](std::unique_ptr<MessageT> message) {
          publisher->publish(std::move(message));
      }, subscriber_options);
  }
}

template<typename MessageT>
GridRelay<MessageT>::~GridRelay()
{
  if (shm_subscriber_) {shm_subscriber_->close();}
}

template class GridRelay<nav_msgs::msg::OccupancyGrid>;
template class GridRelay<nav2_msgs::msg::Costmap>;

ShmOccupancyGridRelayComponent::ShmOccupancyGridRelayComponent(const rclcpp::NodeOptions & options)
: GridRelay("shm_occupancy_grid_relay", "map", options) {}

ShmCostmapRelayComponent::ShmCostmapRelayComponent(const rclcpp::NodeOptions & options)
: GridRelay("shm_costmap_relay", "costmap", options) {}
}  // namespace shm_nav_transport

RCLCPP_COMPONENTS_REGISTER_NODE(shm_nav_transport::ShmOccupancyGridRelayComponent)
RCLCPP_COMPONENTS_REGISTER_NODE(shm_nav_transport::ShmCostmapRelayComponent)
