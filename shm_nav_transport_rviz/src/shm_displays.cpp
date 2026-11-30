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

#include "shm_nav_transport_rviz/shm_displays.hpp"

#include <string>
#include <utility>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/properties/enum_property.hpp>
#include <rviz_common/properties/qos_profile_property.hpp>
#include <rviz_common/properties/status_property.hpp>

namespace shm_nav_transport_rviz
{
nav_msgs::msg::OccupancyGrid::SharedPtr costmap_for_display(const nav2_msgs::msg::Costmap & grid)
{
  shm_nav_transport::MessageTraits<nav2_msgs::msg::Costmap>::encode(grid);
  auto result = std::make_shared<nav_msgs::msg::OccupancyGrid>();
  result->header = grid.header;
  result->info.map_load_time = grid.metadata.map_load_time;
  result->info.width = grid.metadata.size_x;
  result->info.height = grid.metadata.size_y;
  result->info.resolution = grid.metadata.resolution;
  result->info.origin = grid.metadata.origin;
  result->data.reserve(grid.data.size());
  for (auto cost : grid.data) {
    result->data.push_back(shm_nav_transport::cost_to_occupancy(cost));
  }
  return result;
}

ShmGridDisplay::ShmGridDisplay(bool raw_costs)
: raw_costs_(raw_costs)
{
  using namespace shm_nav_transport_interfaces::msg;
  const auto type = raw_costs ? rosidl_generator_traits::name<ShmCostmap>() :
    rosidl_generator_traits::name<ShmOccupancyGrid>();
  topic_property_->setMessageType(QString::fromUtf8(type));
  topic_property_->setDescription("Shared-memory grid metadata topic.");
  qos_profile = shm_transport::make_metadata_qos(true, true, 1);
  topic_property_->subProp("Depth")->setValue(1);
  topic_property_->subProp("History Policy")->setValue("Keep Last");
  topic_property_->subProp("Reliability Policy")->setValue("Reliable");
  topic_property_->subProp("Durability Policy")->setValue("Transient Local");
  if (raw_costs) {color_scheme_property_->setString("costmap");}
  update_topic_property_->hide();
  message_queue_property_->hide();
}

ShmGridDisplay::~ShmGridDisplay() {unsubscribe();}

void ShmGridDisplay::onInitialize()
{
  MapDisplay::onInitialize();
  // Full snapshots have no standard map-update subscription or update QoS controls.
  QObject::disconnect(update_topic_property_, nullptr, this, nullptr);
  update_profile_property_->initialize([](rclcpp::QoS) {});
  update_topic_property_->hide();
}

void ShmGridDisplay::updateTopic()
{
  rviz_common::MessageFilterDisplay<nav_msgs::msg::OccupancyGrid>::updateTopic();
}

void ShmGridDisplay::subscribe()
{
  if (!isEnabled() || topic_property_->isEmpty()) {return;}
  unsubscribe();
  try {
    const auto abstraction = rviz_ros_node_.lock();
    if (!abstraction) {throw std::runtime_error("RViz ROS node is unavailable");}
    auto node = abstraction->get_raw_node();
    shm_nav_transport::ShmSubscriberOptions options;
    options.qos = qos_profile;
    if (raw_costs_) {
      costmap_subscription_ = std::make_unique<shm_nav_transport::ShmCostmapSubscriber>(
        *node, topic_property_->getTopicStd(), [this](nav2_msgs::msg::Costmap::UniquePtr grid) {
          ++messages_received_;
          processMessage(costmap_for_display(*grid));
        }, options);
    } else {
      map_subscription_ = std::make_unique<shm_nav_transport::ShmOccupancyGridSubscriber>(
        *node, topic_property_->getTopicStd(),
        [this](nav_msgs::msg::OccupancyGrid::UniquePtr grid) {
          ++messages_received_;
          nav_msgs::msg::OccupancyGrid::SharedPtr owned = std::move(grid);
          processMessage(owned);
        }, options);
    }
    subscription_start_time_ = node->now();
    setStatus(rviz_common::properties::StatusProperty::Ok, "Topic", "OK");
  } catch (const std::exception & error) {
    setStatus(rviz_common::properties::StatusProperty::Error, "Topic", error.what());
  }
}

void ShmGridDisplay::unsubscribe()
{
  if (map_subscription_) {map_subscription_->close();}
  if (costmap_subscription_) {costmap_subscription_->close();}
  map_subscription_.reset();
  costmap_subscription_.reset();
  unsubscribeToUpdateTopic();
}
}  // namespace shm_nav_transport_rviz
PLUGINLIB_EXPORT_CLASS(shm_nav_transport_rviz::ShmOccupancyGridDisplay, rviz_common::Display)
PLUGINLIB_EXPORT_CLASS(shm_nav_transport_rviz::ShmCostmapDisplay, rviz_common::Display)
