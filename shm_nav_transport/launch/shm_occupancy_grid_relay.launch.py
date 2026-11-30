# Copyright 2026 Maik Knof
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http:#www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Launch a composable occupancy grid relay."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('direction', default_value='ros_to_shm',
                              choices=['ros_to_shm', 'shm_to_ros']),
        DeclareLaunchArgument('input_topic', default_value='map'),
        DeclareLaunchArgument('output_topic', default_value=''),
        ComposableNodeContainer(
            name='shm_occupancy_grid_relay_container', namespace='',
            package='rclcpp_components', executable='component_container',
            composable_node_descriptions=[ComposableNode(
                package='shm_nav_transport',
                plugin='shm_nav_transport::ShmOccupancyGridRelayComponent',
                parameters=[{
                    'common.direction': ParameterValue(
                        LaunchConfiguration('direction'), value_type=str),
                    'common.input_topic': ParameterValue(
                        LaunchConfiguration('input_topic'), value_type=str),
                    'common.output_topic': ParameterValue(
                        LaunchConfiguration('output_topic'), value_type=str),
                }],
            )], output='screen'),
    ])
