# shm_nav_transport_interfaces

Metadata messages for complete grid snapshots. Cell arrays are stored in shared memory and referenced by `shm_transport_interfaces/msg/ShmPayload`.

```text
ShmOccupancyGrid
  std_msgs/Header header
  nav_msgs/MapMetaData info
  shm_transport_interfaces/ShmPayload payload

ShmCostmap
  std_msgs/Header header
  nav2_msgs/CostmapMetaData metadata
  shm_transport_interfaces/ShmPayload payload
```

`ShmOccupancyGrid` preserves the header and `info` from `nav_msgs/msg/OccupancyGrid`. Payload bytes represent signed `int8` occupancy cells in row-major order, including `-1` as byte `255`.

`ShmCostmap` preserves the header and `metadata` from `nav2_msgs/msg/Costmap`. Payload bytes represent unsigned `uint8` costs in row-major order. No occupancy conversion is applied by the transport.

The descriptor identifies an allocation, slot, sequence, byte offset, and byte count. A valid payload contains exactly `width * height` or `size_x * size_y` bytes. Metadata and payload must describe the same snapshot; use the typed publishers to keep them together.

```python
from shm_nav_transport_interfaces.msg import ShmCostmap

metadata = ShmCostmap()
metadata.header.frame_id = 'map'
metadata.metadata.layer = 'semantic_costs'
```

These messages describe full grids. Incremental update messages are outside this interface.
