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

#include <chrono>
#include <memory>
#include <thread>
#include <type_traits>
#include <gtest/gtest.h>
#include <shm_nav_transport/relay_components.hpp>

namespace
{
class Relays : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  template<typename MessageT, typename RelayT>
  void roundtrip()
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    auto source = std::make_shared<rclcpp::Node>("relay_source");
    auto forward_options = rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("common.input_topic", "/relay/input"),
        rclcpp::Parameter("common.output_topic", "/relay/shared"),
        rclcpp::Parameter("shm.slot_count", 3)});
    forward_options.arguments({"--ros-args", "-r", "__node:=forward_relay"});
    auto reverse_options = rclcpp::NodeOptions().parameter_overrides({
        rclcpp::Parameter("common.direction", "shm_to_ros"),
        rclcpp::Parameter("common.input_topic", "/relay/shared"),
        rclcpp::Parameter("common.output_topic", "/relay/output")});
    reverse_options.arguments({"--ros-args", "-r", "__node:=reverse_relay"});
    auto publisher = source->create_publisher<MessageT>(
      "/relay/input", rclcpp::QoS(1).reliable().transient_local());
    MessageT message;
    message.header.frame_id = "map";
    message.header.stamp.sec = 123;
    if constexpr (std::is_same_v<MessageT, nav_msgs::msg::OccupancyGrid>) {
      message.info.width = 4;
      message.info.height = 1;
      message.info.resolution = 0.25;
      message.info.origin.orientation.w = 1.0;
      message.info.origin.position.x = -2;
      message.data = {-1, 0, 50, 100};
    } else {
      message.metadata.size_x = 4;
      message.metadata.size_y = 1;
      message.metadata.resolution = 0.25;
      message.metadata.origin.orientation.w = 1.0;
      message.metadata.origin.position.x = -2;
      message.metadata.layer = "semantic";
      message.metadata.update_time.sec = 12;
      message.data = {0, 253, 254, 255};
    }
    // A map server can publish before either relay exists.
    publisher->publish(message);
    auto forward = std::make_shared<RelayT>(forward_options);
    auto reverse = std::make_shared<RelayT>(reverse_options);
    executor.add_node(source);
    executor.add_node(forward);
    executor.add_node(reverse);
    typename MessageT::ConstSharedPtr received;
    auto subscriber = source->create_subscription<MessageT>(
      "/relay/output", rclcpp::QoS(1).reliable().transient_local(),
      [&received](typename MessageT::ConstSharedPtr grid) {received = grid;});
    auto until_received = [&](int stamp) {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(5);
        do {
          executor.spin_some();
          if (received && received->header.stamp.sec == stamp) {return true;}
          std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } while (std::chrono::steady_clock::now() < deadline);
        return false;
      };
    ASSERT_TRUE(until_received(123));
    EXPECT_EQ(*received, message);
    // Resizing and ring wraparound must preserve every message field.
    if constexpr (std::is_same_v<MessageT, nav_msgs::msg::OccupancyGrid>) {
      message.info.width = 8;
    } else {message.metadata.size_x = 8;}
    message.data.resize(8, 0);
    for (int stamp = 124; stamp < 130; ++stamp) {
      message.header.stamp.sec = stamp;
      publisher->publish(message);
      ASSERT_TRUE(until_received(stamp));
      EXPECT_EQ(*received, message);
    }
    subscriber.reset();
    received.reset();
    subscriber = source->create_subscription<MessageT>(
      "/relay/output", rclcpp::QoS(1).reliable().transient_local(),
      [&received](typename MessageT::ConstSharedPtr grid) {received = grid;});
    ASSERT_TRUE(until_received(129));
    EXPECT_EQ(*received, message);
    executor.remove_node(forward);
    forward.reset();
    // The ROS result owns its cells after the SHM allocation disappears.
    EXPECT_EQ(*received, message);
    executor.remove_node(reverse);
    executor.remove_node(source);
  }
};

TEST_F(Relays, OccupancyGridRoundtrip)
{
  roundtrip<nav_msgs::msg::OccupancyGrid, shm_nav_transport::ShmOccupancyGridRelayComponent>();
}
TEST_F(Relays, CostmapRoundtrip)
{
  roundtrip<nav2_msgs::msg::Costmap, shm_nav_transport::ShmCostmapRelayComponent>();
}
TEST_F(Relays, InvalidConfigurationIsRejected)
{
  auto direction = rclcpp::NodeOptions().parameter_overrides({
      rclcpp::Parameter("common.direction", "invalid")});
  EXPECT_THROW(shm_nav_transport::ShmOccupancyGridRelayComponent{direction}, std::invalid_argument);
  auto slots = rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("shm.slot_count", 0)});
  EXPECT_THROW(shm_nav_transport::ShmCostmapRelayComponent{slots}, std::invalid_argument);
  auto depth = rclcpp::NodeOptions().parameter_overrides({rclcpp::Parameter("ros_qos.depth", 0)});
  EXPECT_THROW(shm_nav_transport::ShmCostmapRelayComponent{depth}, std::invalid_argument);
}
}  // namespace
