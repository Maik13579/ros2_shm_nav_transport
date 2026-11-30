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

#include <gtest/gtest.h>
#include <pluginlib/class_loader.hpp>
#include <rviz_common/display.hpp>
#include <shm_nav_transport_rviz/shm_displays.hpp>

TEST(RvizPlugins, BothDisplayLibrariesLoad)
{
  pluginlib::ClassLoader<rviz_common::Display> loader("rviz_common", "rviz_common::Display");
  EXPECT_NO_THROW(loader.loadLibraryForClass("shm_nav_transport_rviz/ShmOccupancyGrid"));
  EXPECT_NO_THROW(loader.loadLibraryForClass("shm_nav_transport_rviz/ShmCostmap"));
}

TEST(RvizPlugins, RawCostsUseNav2VisualizationTranslation)
{
  nav2_msgs::msg::Costmap grid;
  grid.header.frame_id = "map";
  grid.metadata.size_x = 256;
  grid.metadata.size_y = 1;
  grid.metadata.resolution = 0.05;
  grid.metadata.origin.orientation.w = 1;
  grid.metadata.origin.position.x = -3;
  for (unsigned int value = 0; value < 256; ++value) {
    grid.data.push_back(value);
                                                                                 }
  auto display = shm_nav_transport_rviz::costmap_for_display(grid);
  EXPECT_EQ(display->header, grid.header);
  EXPECT_EQ(display->info.origin, grid.metadata.origin);
  ASSERT_EQ(display->data.size(), 256u);
  EXPECT_EQ(display->data[0], 0);
  EXPECT_EQ(display->data[1], 1);
  EXPECT_EQ(display->data[252], 98);
  EXPECT_EQ(display->data[253], 99);
  EXPECT_EQ(display->data[254], 100);
  EXPECT_EQ(display->data[255], -1);
  for (unsigned int value = 2; value < 253; ++value) {
    EXPECT_GE(display->data[value], display->data[value - 1]);
  }
  EXPECT_EQ(grid.data[254], 254);
}
