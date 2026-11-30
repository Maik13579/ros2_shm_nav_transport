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

"""Reject invalid grids before allocating or publishing any payload."""
import math

from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
import pytest
from shm_nav_transport_py.transport import _metadata, _validate


def valid(msg_type):
    message = msg_type()
    message.header.frame_id = 'map'
    info = message.info if msg_type is OccupancyGrid else message.metadata
    if msg_type is OccupancyGrid:
        info.width, info.height = 2, 1
        message.data = [-1, 100]
    else:
        info.size_x, info.size_y = 2, 1
        message.data = [0, 255]
    info.resolution = 0.05
    info.origin.orientation.w = 1.0
    return message, info


@pytest.mark.parametrize('msg_type', [OccupancyGrid, Costmap])
@pytest.mark.parametrize('invalid', ['empty_frame', 'size', 'resolution_zero', 'resolution_nan',
                                     'position_inf', 'orientation_zero', 'orientation_nan'])
def test_reject_invalid_geometry(msg_type, invalid):
    message, info = valid(msg_type)
    if invalid == 'empty_frame':
        message.header.frame_id = ''
    elif invalid == 'size':
        message.data = [0]
    elif invalid == 'resolution_zero':
        info.resolution = 0.0
    elif invalid == 'resolution_nan':
        info.resolution = math.nan
    elif invalid == 'position_inf':
        info.origin.position.x = math.inf
    elif invalid == 'orientation_zero':
        info.origin.orientation.w = 0.0
    else:
        info.origin.orientation.x = math.nan
    with pytest.raises(ValueError):
        _metadata(message)


def test_occupancy_unknown_and_range():
    message, _ = valid(OccupancyGrid)
    _validate(message)
    message.data = [-2, 100]
    with pytest.raises(ValueError):
        _validate(message)
    message.data = [0, 101]
    with pytest.raises(ValueError):
        _validate(message)
