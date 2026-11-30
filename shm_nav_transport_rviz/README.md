# shm_nav_transport_rviz

RViz displays for shared-memory grid topics:

| Display | Metadata type | Appearance |
| --- | --- | --- |
| SHM Occupancy Grid | `shm_nav_transport_interfaces/msg/ShmOccupancyGrid` | Standard occupancy map palette |
| SHM Costmap | `shm_nav_transport_interfaces/msg/ShmCostmap` | Nav2 costmap palette |

Add a display in RViz and select the metadata topic, for example `/map/_shm` or `/costmap/_shm`. Set RViz's Fixed Frame to the grid frame, or provide the required TF transform. The display defaults to reliable, transient local QoS; its Topic properties allow changes for other publishers.

Both displays reuse RViz's map renderer and its position, resolution, alpha, and TF controls. They consume complete snapshots and do not subscribe to standard map-update topics.

The costmap display converts raw costs to RViz's occupancy-based costmap palette: free to `0`, costs `1..252` to `1..98`, inscribed `253` to `99`, lethal `254` to `100`, and unknown `255` to `-1`. This conversion is only for visualization. Transport and Nav2 layers retain all raw values.

```yaml
Class: shm_nav_transport_rviz/ShmCostmap
Name: SHM Costmap
Enabled: true
Topic:
  Value: /costmap/_shm
```
