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

"""Grid adapters over the shared-memory payload transport."""

from array import array
import math

from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
from shm_nav_transport_interfaces.msg import ShmCostmap, ShmOccupancyGrid
from shm_transport_py import make_metadata_qos, RingBufferOptions
from shm_transport_py import ShmPublisher as PayloadPublisher
from shm_transport_py import ShmSubscriber as PayloadSubscriber

_TYPES = {OccupancyGrid: ShmOccupancyGrid, Costmap: ShmCostmap}


def _validate(message):
    if isinstance(message, OccupancyGrid):
        info = message.info
        width, height = info.width, info.height
        if any(value < -1 or value > 100 for value in message.data):
            raise ValueError('occupancy must be -1 or 0..100')
    else:
        info = message.metadata
        width, height = info.size_x, info.size_y
    position, rotation = info.origin.position, info.origin.orientation
    norm = sum(v * v for v in (rotation.x, rotation.y, rotation.z, rotation.w))
    values = (info.resolution, position.x, position.y, position.z, norm,
              position.x + width * info.resolution, position.y + height * info.resolution)
    if (not message.header.frame_id or not width or not height or
            width * height != len(message.data) or
            not all(math.isfinite(value) for value in values) or
            info.resolution <= 0 or abs(norm - 1.0) > 1e-5):
        raise ValueError('invalid grid geometry, frame, or cell count')


def _metadata(message):
    _validate(message)
    result = _TYPES[type(message)]()
    result.header = message.header
    if isinstance(message, OccupancyGrid):
        result.info = message.info
    else:
        result.metadata = message.metadata
    return result


class ShmPublisher:
    """Publish typed grid metadata with shared-memory cell bytes."""

    def __init__(self, node, topic, msg_type, *, slot_count=8, slot_size_bytes=0,
                 allow_resize=False, name_prefix='ros2_shm_nav', qos_profile=None):
        if msg_type not in _TYPES:
            raise TypeError('expected OccupancyGrid or Costmap')
        self._msg_type = msg_type
        self._transport = PayloadPublisher(
            node, topic, _TYPES[msg_type],
            options=RingBufferOptions(slot_count=slot_count, slot_size_bytes=slot_size_bytes,
                                      allow_resize=allow_resize, name_prefix=name_prefix),
            qos_profile=qos_profile or make_metadata_qos(True, True))

    def publish(self, message):
        """Return the descriptor of a complete validated snapshot."""
        if not isinstance(message, self._msg_type):
            raise TypeError('message does not match publisher type')
        metadata = _metadata(message)
        return self._transport.publish(memoryview(message.data).cast('B'), metadata)

    @property
    def metadata_topic(self):
        return self._transport.metadata_topic

    @property
    def publisher(self):
        return self._transport.publisher

    @property
    def shm_name(self):
        return self._transport.shm_name

    def close(self):
        """Destroy the endpoint and unlink its allocation."""
        self._transport.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()


class ShmSubscriber:
    """Deliver owned grid messages; discard invalid or overwritten snapshots."""

    def __init__(self, node, topic, msg_type, callback, *, qos_profile=None, callback_group=None):
        if msg_type not in _TYPES:
            raise TypeError('expected OccupancyGrid or Costmap')
        if not callable(callback):
            raise TypeError('callback must be callable')

        def receive(data, metadata):
            message = msg_type()
            message.header = metadata.header
            if msg_type is OccupancyGrid:
                message.info = metadata.info
                message.data = array('b')
            else:
                message.metadata = metadata.metadata
                message.data = array('B')
            message.data.frombytes(data)
            try:
                _validate(message)
            except ValueError as error:
                node.get_logger().warning(f'Rejected grid snapshot: {error}')
                return
            callback(message)

        self._transport = PayloadSubscriber(
            node, topic, receive, _TYPES[msg_type],
            qos_profile=qos_profile or make_metadata_qos(True, True),
            callback_group=callback_group)

    @property
    def metadata_topic(self):
        return self._transport.metadata_topic

    @property
    def subscription(self):
        return self._transport.subscription

    def close(self):
        """Destroy the endpoint and release its mapping."""
        self._transport.close()

    def __enter__(self):
        return self

    def __exit__(self, *_):
        self.close()
