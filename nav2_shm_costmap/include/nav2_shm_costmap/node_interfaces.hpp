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

#include <utility>
#include <rclcpp/create_publisher.hpp>
#include <rclcpp/create_subscription.hpp>

namespace nav2_shm_costmap
{
/// Create ROS endpoints from interfaces without relying on a Nav2 node's factory overloads.
class NodeInterfaces
{
public:
  template<typename NodeT>
  explicit NodeInterfaces(NodeT & node)
  : parameters_(node.get_node_parameters_interface()), topics_(node.get_node_topics_interface()),
    logger_(node.get_logger()) {}
  auto get_logger() const {return logger_;}
  template<typename T>
  auto create_publisher(const std::string & topic, const rclcpp::QoS & qos)
  {
    return rclcpp::create_publisher<T>(parameters_, topics_, topic, qos);
  }
  template<typename T, typename Callback>
  auto create_subscription(
    const std::string & topic, const rclcpp::QoS & qos,
    Callback && callback, const rclcpp::SubscriptionOptions & options)
  {
    return rclcpp::create_subscription<T>(parameters_, topics_, topic, qos,
             std::forward<Callback>(callback), options);
  }

private:
  rclcpp::node_interfaces::NodeParametersInterface::SharedPtr parameters_;
  rclcpp::node_interfaces::NodeTopicsInterface::SharedPtr topics_;
  rclcpp::Logger logger_;
};

template<typename NodeT, typename T>
T parameter(NodeT & node, const std::string & name, const T & value)
{
  if (!node.has_parameter(name)) {node.declare_parameter(name, value);}
  return node.get_parameter(name).template get_value<T>();
}
}  // namespace nav2_shm_costmap
