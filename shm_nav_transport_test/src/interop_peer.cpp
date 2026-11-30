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
#include <iostream>
#include <memory>
#include <poll.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <type_traits>
#include <unistd.h>
#include <shm_nav_transport/shm_publisher.hpp>
#include <shm_nav_transport/shm_subscriber.hpp>

template<typename T>
T grid(std::uint32_t width, int generation)
{
  T result;
  result.header.frame_id = "map";
  result.header.stamp.sec = generation;
  result.header.stamp.nanosec = 1234;
  if constexpr (std::is_same_v<T, nav_msgs::msg::OccupancyGrid>) {
    result.info.width = width;
    result.info.height = 1;
    result.info.resolution = 0.25;
    result.info.origin.position.x = -2;
    result.info.origin.position.y = 3;
    result.info.origin.orientation.w = 1;
    result.info.map_load_time.sec = 7;
    result.info.map_load_time.nanosec = 8;
    const std::int8_t values[]{-1, 0, 50, 100};
    for (std::uint32_t i = 0; i < width; ++i) {
      result.data.push_back(values[(i + generation) % 4]);
    }
  } else {
    result.metadata.size_x = width;
    result.metadata.size_y = 1;
    result.metadata.resolution = 0.25;
    result.metadata.origin.position.x = -2;
    result.metadata.origin.position.y = 3;
    result.metadata.origin.orientation.w = 1;
    result.metadata.map_load_time.sec = 7;
    result.metadata.map_load_time.nanosec = 8;
    result.metadata.update_time.sec = 9;
    result.metadata.update_time.nanosec = 10;
    result.metadata.layer = "semantic";
    for (std::uint32_t i = 0; i < width; ++i) {
      result.data.push_back((i + generation) % 256);
    }
  }
  return result;
}

template<typename T>
int run(rclcpp::Node & node, const std::string & role, const std::string & topic)
{
  std::unique_ptr<shm_nav_transport::ShmPublisher<T>> publisher;
  std::unique_ptr<shm_nav_transport::ShmSubscriber<T>> subscriber;
  if (role == "publisher") {
    shm_nav_transport::ShmPublisherOptions options;
    options.ring.slot_count = 3;
    options.ring.allow_resize = true;
    publisher = std::make_unique<shm_nav_transport::ShmPublisher<T>>(node, topic, options);
  } else if (role == "subscriber") {
    subscriber = std::make_unique<shm_nav_transport::ShmSubscriber<T>>(node, topic,
        [](std::unique_ptr<T> message) {
          const auto expected = grid<T>(message->data.size(), message->header.stamp.sec);
          if (*message != expected) {throw std::runtime_error("grid fields or payload differ");}
          std::cout << "DATA " << message->header.stamp.sec << ' ' << message->data.size() <<
            std::endl;
      });
  } else {throw std::invalid_argument("unknown peer role");}
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(node.get_node_base_interface());
  std::cout << "READY" << std::endl;
  while (rclcpp::ok()) {
    pollfd input{STDIN_FILENO, POLLIN, 0};
    if (poll(&input, 1, 0) > 0) {
      std::string line;
      if (!std::getline(std::cin, line) || line == "QUIT") {break;}
      std::istringstream command(line);
      std::string verb;
      std::uint32_t width = 0;
      int generation = 0;
      command >> verb >> width >> generation;
      if (!publisher || verb != "WRITE" || width == 0 || generation < 0) {
        throw std::invalid_argument("expected WRITE width generation");
      }
      auto descriptor = publisher->publish(grid<T>(width, generation));
      std::cout << "OK " << descriptor.shm_name << std::endl;
    }
    executor.spin_some();
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return 0;
}

int main(int argc, char ** argv)
{
  try {
    rclcpp::init(argc, argv);
    if (argc != 4) {throw std::invalid_argument("expected kind role topic");}
    auto node = std::make_shared<rclcpp::Node>("shm_nav_cpp_peer");
    int result;
    if (std::string(argv[1]) == "map") {
      result = run<nav_msgs::msg::OccupancyGrid>(*node, argv[2], argv[3]);
    } else if (std::string(argv[1]) == "costmap") {
      result = run<nav2_msgs::msg::Costmap>(*node, argv[2], argv[3]);
    } else {throw std::invalid_argument("unknown grid kind");}
    node.reset();
    rclcpp::shutdown();
    return result;
  } catch (const std::exception & error) {
    std::cerr << "ERROR " << error.what() << std::endl;
    if (rclcpp::ok()) {rclcpp::shutdown();}
    return 1;
  }
}
