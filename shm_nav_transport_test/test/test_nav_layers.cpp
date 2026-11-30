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

#include <algorithm>
#include <chrono>
#include <functional>
#include <memory>
#include <thread>
#include <type_traits>
#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <nav2_shm_costmap/shm_layers.hpp>
#include <nav2_shm_costmap/shm_publishers.hpp>
#include <shm_nav_transport/shm_publisher.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

using namespace std::chrono_literals;
using nav2_costmap_2d::Layer;
using nav2_costmap_2d::LayeredCostmap;
using nav2_costmap_2d::Costmap2D;

namespace
{
// The installed Nav2 Layer defines the node and TF types used by its plugins.
struct NavTypes : Layer
{
  using Node = decltype(node_)::element_type;
  using Buffer = std::remove_pointer_t<decltype(tf_)>;
};

nav_msgs::msg::OccupancyGrid map_message()
{
  nav_msgs::msg::OccupancyGrid map;
  map.header.frame_id = "map";
  map.info.width = 4;
  map.info.height = 1;
  map.info.resolution = 1.0;
  map.info.origin.orientation.w = 1;
  map.data = {-1, 0, 50, 100};
  return map;
}

nav2_msgs::msg::Costmap cost_message()
{
  nav2_msgs::msg::Costmap map;
  map.header.frame_id = "map";
  map.metadata.size_x = 4;
  map.metadata.size_y = 1;
  map.metadata.resolution = 1.0;
  map.metadata.origin.orientation.w = 1;
  map.data = {0, 253, 254, 255};
  return map;
}

class NavLayers : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
  void SetUp() override
  {
    node = std::make_shared<NavTypes::Node>("shm_nav_layer_test");
    producer = std::make_shared<rclcpp::Node>("shm_nav_layer_producer");
    set("map_topic", std::string("map"));
    set("track_unknown_space", true);
    set("use_maximum", false);
    set("lethal_cost_threshold", 100);
    set("unknown_cost_value", 255);
    set("inscribed_obstacle_cost_value", 99);
    set("trinary_costmap", true);
    set("transform_tolerance", 0.0);
    buffer = std::make_unique<NavTypes::Buffer>(node->get_clock());
    group = node->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    executor.add_node(node->get_node_base_interface());
    executor.add_node(producer);
  }
  void TearDown() override
  {
    executor.remove_node(node->get_node_base_interface());
    executor.remove_node(producer);
    node->shutdown();
    node.reset();
    producer.reset();
  }
  template<typename T>
  void set(const std::string & name, const T & value)
  {
    if (!node->has_parameter(name)) {node->declare_parameter(name, value);} else {
      node->set_parameter(rclcpp::Parameter(name, value));
    }
  }
  auto parent(bool rolling = false)
  {
    auto result = std::make_unique<LayeredCostmap>(rolling ? "odom" : "map", rolling, true);
    result->resizeMap(4, 1, 1.0, 0, 0);
    return result;
  }
  template<typename T>
  void initialize(LayeredCostmap & parent, std::shared_ptr<T> layer, const std::string & name)
  {
    parent.addPlugin(layer);
    layer->initialize(&parent, name, buffer.get(), node, group);
    layer->activate();
  }
  bool until(const std::function<bool()> & condition)
  {
    const auto deadline = std::chrono::steady_clock::now() + 5s;
    do {
      executor.spin_some();
      if (condition()) {return true;}
      std::this_thread::sleep_for(1ms);
    } while (std::chrono::steady_clock::now() < deadline);
    return false;
  }
  void pump()
  {
    const auto deadline = std::chrono::steady_clock::now() + 100ms;
    while (std::chrono::steady_clock::now() < deadline) {
      executor.spin_some();
      std::this_thread::sleep_for(1ms);
    }
  }
  std::shared_ptr<NavTypes::Node> node;
  rclcpp::Node::SharedPtr producer;
  std::unique_ptr<NavTypes::Buffer> buffer;
  rclcpp::CallbackGroup::SharedPtr group;
  rclcpp::executors::SingleThreadedExecutor executor;
};

TEST_F(NavLayers, AllFourPluginsInstantiate)
{
  pluginlib::ClassLoader<Layer> loader("nav2_costmap_2d", "nav2_costmap_2d::Layer");
  for (const auto * name : {"ShmOccupancyGridLayer", "ShmCostmapLayer",
      "ShmOccupancyGridPublisher", "ShmCostmapPublisher"})
  {
    EXPECT_NO_THROW(loader.createSharedInstance(std::string("nav2_shm_costmap::") + name));
  }
}

TEST_F(NavLayers, OccupancyInterpretationMatchesStaticLayer)
{
  set("trinary_costmap", false);
  set("shared.map_topic", std::string("/shared_map"));
  set("standard.map_topic", std::string("/standard_map"));
  auto shared_parent = parent();
  auto standard_parent = parent();
  auto shared = std::make_shared<nav2_shm_costmap::ShmOccupancyGridLayer>();
  auto standard = std::make_shared<nav2_costmap_2d::StaticLayer>();
  initialize(*shared_parent, shared, "shared");
  initialize(*standard_parent, standard, "standard");
  shm_nav_transport::ShmOccupancyGridPublisher shared_pub(*producer, "/shared_map");
  auto standard_pub = producer->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "/standard_map", rclcpp::QoS(1).reliable().transient_local());
  auto message = map_message();
  shared_pub.publish(message);
  standard_pub->publish(message);
  ASSERT_TRUE(until([&]() {
      shared_parent->updateMap(0, 0, 0);
      standard_parent->updateMap(0, 0, 0);
      return shared->getSizeInCellsX() == 4 && standard->getSizeInCellsX() == 4;
    }));
  EXPECT_TRUE(std::equal(shared->getCharMap(), shared->getCharMap() + 4, standard->getCharMap()));
  EXPECT_EQ(shared->getCost(0, 0), 255);
  EXPECT_EQ(shared->getCost(1, 0), 0);
  EXPECT_EQ(shared->getCost(2, 0), 127);
  EXPECT_EQ(shared->getCost(3, 0), 254);
}

TEST_F(NavLayers, RawValuesAreDeferredUntilCostmapCycle)
{
  set("shared.map_topic", std::string("/raw_deferred"));
  auto grid = parent();
  auto layer = std::make_shared<nav2_shm_costmap::ShmCostmapLayer>();
  initialize(*grid, layer, "shared");
  shm_nav_transport::ShmCostmapPublisher pub(*producer, "/raw_deferred");
  ASSERT_TRUE(until([&]() {return pub.metadata_publisher()->get_subscription_count() > 0;}));
  auto message = cost_message();
  message.metadata.size_x = 256;
  message.data.clear();
  for (unsigned int i = 0; i < 256; ++i) {
    message.data.push_back(i);
                                                                    }
  pub.publish(message);
  pump();
  EXPECT_EQ(grid->getCostmap()->getSizeInCellsX(), 4u);
  EXPECT_EQ(layer->getSizeInCellsX(), 0u);
  ASSERT_TRUE(until([&]() {grid->updateMap(0, 0, 0); return layer->getSizeInCellsX() == 256;}));
  EXPECT_TRUE(std::equal(message.data.begin(), message.data.end(),
      grid->getCostmap()->getCharMap()));
}

TEST_F(NavLayers, LatestSnapshotGeometryResetAndReactivation)
{
  set("shared.map_topic", std::string("/raw_resize"));
  auto grid = parent();
  auto layer = std::make_shared<nav2_shm_costmap::ShmCostmapLayer>();
  initialize(*grid, layer, "shared");
  shm_nav_transport::ShmPublisherOptions options;
  options.ring.allow_resize = true;
  shm_nav_transport::ShmCostmapPublisher pub(*producer, "/raw_resize", options);
  auto message = cost_message();
  pub.publish(message);
  ASSERT_TRUE(until([&]() {grid->updateMap(0, 0, 0); return layer->getSizeInCellsX() == 4;}));
  message.metadata.size_x = 3;
  message.metadata.size_y = 2;
  message.metadata.resolution = 0.5;
  message.metadata.origin.position.x = -1;
  message.metadata.origin.position.y = 2;
  message.data = {1, 2, 3, 4, 5, 6};
  pub.publish(message);
  ASSERT_TRUE(until([&]() {grid->updateMap(0, 0, 0); return layer->getSizeInCellsX() == 3;}));
  EXPECT_EQ(grid->getCostmap()->getSizeInCellsY(), 2u);
  EXPECT_DOUBLE_EQ(grid->getCostmap()->getOriginX(), -1);
  layer->reset();
  grid->updateMap(0, 0, 0);
  EXPECT_TRUE(std::equal(message.data.begin(), message.data.end(),
      grid->getCostmap()->getCharMap()));
  layer->deactivate();
  message.data.assign(6, 77);
  pub.publish(message);
  pump();
  grid->updateMap(0, 0, 0);
  EXPECT_EQ(layer->getCost(0, 0), 1);
  layer->activate();
  ASSERT_TRUE(until([&]() {grid->updateMap(0, 0, 0); return layer->getCost(0, 0) == 77;}));
}

TEST_F(NavLayers, InvalidMetadataAndRotatedOriginsLeaveTheMapIntact)
{
  set("shared.map_topic", std::string("/raw_invalid"));
  auto grid = parent();
  auto layer = std::make_shared<nav2_shm_costmap::ShmCostmapLayer>();
  initialize(*grid, layer, "shared");
  shm_nav_transport::ShmCostmapPublisher pub(*producer, "/raw_invalid");
  auto message = cost_message();
  pub.publish(message);
  ASSERT_TRUE(until([&]() {grid->updateMap(0, 0, 0); return layer->getSizeInCellsX() == 4;}));
  message.metadata.origin.orientation.z = 0.6;
  message.metadata.origin.orientation.w = 0.8;
  message.data.assign(4, 80);
  pub.publish(message);
  pump();
  grid->updateMap(0, 0, 0);
  EXPECT_EQ(layer->getCost(0, 0), 0);
  shm_transport::ShmPublisherOptions options;
  options.qos = shm_transport::make_metadata_qos(true, true, 1);
  shm_transport::ShmPublisher<shm_nav_transport_interfaces::msg::ShmCostmap> forged(
    *producer, "/raw_invalid", options);
  auto metadata = shm_nav_transport::MessageTraits<nav2_msgs::msg::Costmap>::encode(cost_message());
  metadata.metadata.size_x = 5;
  forged.publish(std::vector<std::uint8_t>{80, 80, 80, 80}, metadata);
  pump();
  grid->updateMap(0, 0, 0);
  EXPECT_EQ(layer->getCost(0, 0), 0);
  EXPECT_EQ(layer->getSizeInCellsX(), 4u);
}

TEST_F(NavLayers, MaximumMergeKeepsUnknownTransparent)
{
  set("use_maximum", true);
  set("shared.map_topic", std::string("/raw_max"));
  auto grid = parent();
  auto layer = std::make_shared<nav2_shm_costmap::ShmCostmapLayer>();
  initialize(*grid, layer, "shared");
  shm_nav_transport::ShmCostmapPublisher pub(*producer, "/raw_max");
  pub.publish(cost_message());
  ASSERT_TRUE(until([&]() {grid->updateMap(0, 0, 0); return layer->getSizeInCellsX() == 4;}));
  Costmap2D master(4, 1, 1.0, 0, 0, 9);
  layer->updateCosts(master, 0, 0, 4, 1);
  EXPECT_EQ(master.getCost(0, 0), 9);
  EXPECT_EQ(master.getCost(1, 0), 253);
  EXPECT_EQ(master.getCost(2, 0), 254);
  EXPECT_EQ(master.getCost(3, 0), 9);
}

TEST_F(NavLayers, RollingCostmapSamplesThroughTf)
{
  set("shared.map_topic", std::string("/raw_rolling"));
  // Timeout-based lookups require an executor servicing the TF subscriptions.
  tf2_ros::TransformListener listener(*buffer, true);
  auto grid = parent(true);
  auto layer = std::make_shared<nav2_shm_costmap::ShmCostmapLayer>();
  geometry_msgs::msg::TransformStamped transform;
  transform.header.frame_id = "map";
  transform.child_frame_id = "odom";
  transform.transform.translation.x = 10;
  transform.transform.rotation.w = 1;
  ASSERT_TRUE(buffer->setTransform(transform, "test", true));
  initialize(*grid, layer, "shared");
  shm_nav_transport::ShmCostmapPublisher pub(*producer, "/raw_rolling");
  auto message = cost_message();
  message.metadata.origin.position.x = 10;
  pub.publish(message);
  ASSERT_TRUE(until([&]() {
      grid->updateMap(2, 0.5, 0);
      return layer->getSizeInCellsX() == 4 && grid->getCostmap()->getCost(1, 0) == 253;
    }));
  EXPECT_EQ(grid->getCostmap()->getSizeInCellsX(), 4u);
  EXPECT_EQ(grid->getCostmap()->getCost(2, 0), 254);
  // Costs stay attached to world positions as the window's cell indices change.
  const auto expect_world_cost = [&grid](double world_x, unsigned int expected) {
      unsigned int mx = 0;
      unsigned int my = 0;
      ASSERT_TRUE(grid->getCostmap()->worldToMap(world_x, 0.5, mx, my));
      EXPECT_EQ(static_cast<unsigned int>(grid->getCostmap()->getCost(mx, my)), expected)
        << "at world x=" << world_x;
    };
  for (double robot_x : {0.0, -0.25}) {
    SCOPED_TRACE(robot_x);
    grid->updateMap(robot_x, 0.5, 0);
    EXPECT_LT(grid->getCostmap()->getOriginX(), 0.0);
    expect_world_cost(-0.5, 255);
    expect_world_cost(0.5, 0);
    expect_world_cost(1.5, 253);
  }
}

class FillLayer : public Layer
{
public:
  explicit FillLayer(std::uint8_t value, bool bounds = true)
  : value_(value), bounds_(bounds) {}
  void onInitialize() override {enabled_ = true; current_ = true;}
  void setValue(std::uint8_t value) {value_ = value;}
  void reset() override {}
  bool isClearable() override {return false;}
  void updateBounds(
    double, double, double, double * x0, double * y0,
    double * x1, double * y1) override
  {
    if (bounds_) {*x0 = 0; *y0 = 0; *x1 = 4; *y1 = 1;}
  }
  void updateCosts(Costmap2D & grid, int, int, int, int) override
  {
    grid.setCost(0, 0, value_);
    grid.setCost(1, 0, 253);
    grid.setCost(2, 0, 254);
    grid.setCost(3, 0, 255);
  }

private:
  std::uint8_t value_;
  bool bounds_;
};

TEST_F(NavLayers, ExportersSeeTheFinalFilteredGridWithoutChangingIt)
{
  for (bool raw : {true, false}) {
    auto grid = parent();
    auto input = std::make_shared<FillLayer>(1);
    initialize(*grid, input, "input");
    auto filter = std::make_shared<FillLayer>(42, false);
    grid->addFilter(filter);
    filter->initialize(grid.get(), "filter", buffer.get(), node, group);
    const std::string name = raw ? "raw_export" : "map_export";
    const std::string topic = "/" + name;
    set(name + ".topic", topic);
    set(name + ".publish_frequency", 0.0);
    std::shared_ptr<Layer> output = raw ?
      std::static_pointer_cast<Layer>(std::make_shared<nav2_shm_costmap::ShmCostmapPublisher>()) :
      std::static_pointer_cast<Layer>(
        std::make_shared<nav2_shm_costmap::ShmOccupancyGridPublisher>());
    grid->addFilter(output);
    output->initialize(grid.get(), name, buffer.get(), node, group);
    output->activate();
    grid->updateMap(0, 0, 0);
    std::vector<std::uint8_t> values;
    // Subscribe after publication to exercise retained metadata and allocation lifetime.
    std::unique_ptr<shm_nav_transport::ShmCostmapSubscriber> raw_sub;
    std::unique_ptr<shm_nav_transport::ShmOccupancyGridSubscriber> map_sub;
    if (raw) {
      raw_sub = std::make_unique<shm_nav_transport::ShmCostmapSubscriber>(*producer, topic,
          [&](nav2_msgs::msg::Costmap::UniquePtr map) {values = map->data;});
    } else {
      map_sub = std::make_unique<shm_nav_transport::ShmOccupancyGridSubscriber>(*producer, topic,
          [&](nav_msgs::msg::OccupancyGrid::UniquePtr map) {
            for (auto value : map->data) {
              values.push_back(static_cast<std::uint8_t>(value));
            }
        });
    }
    ASSERT_TRUE(until([&]() {return !values.empty();}));
    EXPECT_EQ(values[0], raw ? 42 : shm_nav_transport::cost_to_occupancy(42));
    EXPECT_EQ(values[1], raw ? 253 : 99);
    EXPECT_EQ(values[2], raw ? 254 : 100);
    EXPECT_EQ(values[3], 255);
    EXPECT_EQ(grid->getCostmap()->getCost(0, 0), 42);
    EXPECT_EQ(grid->getCostmap()->getCost(2, 0), 254);
    output->deactivate();
  }
}

TEST_F(NavLayers, ExporterRejectsPlacementBeforeOtherFilters)
{
  auto grid = parent();
  auto output = std::make_shared<nav2_shm_costmap::ShmCostmapPublisher>();
  auto later = std::make_shared<FillLayer>(1, false);
  grid->addFilter(output);
  output->initialize(grid.get(), "output", buffer.get(), node, group);
  grid->addFilter(later);
  EXPECT_THROW(output->activate(), std::logic_error);
}
TEST_F(NavLayers, ExporterRateLimitAndDeactivationDoNotAffectNavigationCosts)
{
  auto grid = parent();
  auto input = std::make_shared<FillLayer>(1);
  initialize(*grid, input, "input");
  set("output.topic", std::string("/export_rate"));
  set("output.publish_frequency", 0.5);
  auto output = std::make_shared<nav2_shm_costmap::ShmCostmapPublisher>();
  grid->addFilter(output);
  output->initialize(grid.get(), "output", buffer.get(), node, group);
  output->activate();
  std::vector<int> received;
  shm_nav_transport::ShmCostmapSubscriber subscriber(*producer, "/export_rate",
    [&](nav2_msgs::msg::Costmap::UniquePtr map) {received.push_back(map->data[0]);});
  grid->updateMap(0, 0, 0);
  ASSERT_TRUE(until([&]() {return !received.empty();}));
  input->setValue(22);
  grid->updateMap(0, 0, 0);
  pump();
  EXPECT_EQ(received, std::vector<int>({1}));
  EXPECT_EQ(grid->getCostmap()->getCost(0, 0), 22);
  output->deactivate();
  input->setValue(33);
  grid->updateMap(0, 0, 0);
  pump();
  EXPECT_EQ(received.size(), 1u);
  output->activate();
  grid->updateMap(0, 0, 0);
  ASSERT_TRUE(until([&]() {return received.size() == 2;}));
  EXPECT_EQ(received.back(), 33);
}

}  // namespace
