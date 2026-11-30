# shm_nav_transport_py

Python publishers and subscribers for complete occupancy grids and Nav2 costmaps. Cell arrays use the standard ROS message types; signed occupancy values are preserved.

```python
import rclpy
from nav_msgs.msg import OccupancyGrid
from shm_nav_transport_py import ShmPublisher, ShmSubscriber

rclpy.init()
node = rclpy.create_node('shared_map')
publisher = ShmPublisher(node, 'map', OccupancyGrid,
                         slot_count=4, allow_resize=True)
subscriber = ShmSubscriber(node, 'map', OccupancyGrid,
                           lambda grid: node.get_logger().info(str(grid.data)))

message = OccupancyGrid()
message.header.frame_id = 'map'
message.info.resolution = 0.05
message.info.width = 2
message.info.height = 2
message.info.origin.orientation.w = 1.0
message.data = [-1, 0, 50, 100]
publisher.publish(message)
rclpy.spin(node)
```

Use `nav2_msgs.msg.Costmap` in place of `OccupancyGrid` for raw navigation costs. Its `metadata` and all cell values are preserved.

Publisher keyword options are `slot_count=8`, `slot_size_bytes=0`, `allow_resize=False`, `name_prefix='ros2_shm_nav'`, and `qos_profile=None`. Capacity zero is inferred from the first grid. Both endpoints default to reliable, transient local, KEEP_LAST(1). A subscriber additionally accepts `qos_profile` and `callback_group`.

`publish(message)` returns a `ShmPayload` descriptor. Invalid geometry or cell counts raise `ValueError`. Invalid or overwritten received snapshots are dropped. Callback exceptions propagate to the executor.

Both endpoints expose `metadata_topic` and support `close()` and context managers. Publishers also expose `publisher` and `shm_name`; subscribers expose `subscription`. Close endpoints before destroying their node. A subscriber receives an owned message with an independent cell array.

```python
from nav2_msgs.msg import Costmap
from shm_transport_py import make_metadata_qos
from shm_nav_transport_py import ShmSubscriber

with ShmSubscriber(node, 'costmap', Costmap, consume_costmap,
                   qos_profile=make_metadata_qos(True, False)) as subscriber:
    rclpy.spin(node)
```
