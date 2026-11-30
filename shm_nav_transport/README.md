# shm_nav_transport

C++ adapters for `nav_msgs::msg::OccupancyGrid` and `nav2_msgs::msg::Costmap`. Include the typed endpoint headers and link the exported `shm_nav_transport::shm_nav_transport` target.

```cpp
#include <shm_nav_transport/shm_publisher.hpp>
#include <shm_nav_transport/shm_subscriber.hpp>

shm_nav_transport::ShmPublisherOptions options;
options.ring.slot_count = 4;
options.ring.allow_resize = true;
shm_nav_transport::ShmOccupancyGridPublisher publisher(*node, "map", options);

shm_nav_transport::ShmOccupancyGridSubscriber subscriber(
  *node, "map",
  [](std::unique_ptr<nav_msgs::msg::OccupancyGrid> map) {
    // The callback owns the map and its cell array.
  });
nav_msgs::msg::OccupancyGrid map_message;
map_message.header.frame_id = "map";
map_message.info.resolution = 0.05;
map_message.info.width = 2;
map_message.info.height = 2;
map_message.info.origin.orientation.w = 1.0;
map_message.data = {-1, 0, 50, 100};
publisher.publish(map_message);
```

Use `ShmCostmapPublisher` and `ShmCostmapSubscriber` for Nav2 costmaps. The templates `ShmPublisher<MessageT>` and `ShmSubscriber<MessageT>` accept either supported message type. Nodes are passed by reference; publishers also preserve lifecycle-node publisher behavior.

Publisher options contain `ring` (core `RingBufferOptions`) and `qos`. The default ring has eight slots, infers capacity from the first grid, and does not resize. Set `ring.slot_size_bytes` to reserve capacity or `ring.allow_resize` to permit larger grids. Resizing creates a new allocation and can invalidate older descriptors. Each publisher owns its allocation.

Subscriber options contain `qos` and `subscription_options`, including a callback group. Both endpoints default to reliable, transient local, KEEP_LAST(1). For a volatile producer, configure subscribers with compatible volatile durability.

```cpp
shm_nav_transport::ShmSubscriberOptions options;
options.qos = shm_transport::make_metadata_qos(true, false, 1);
options.subscription_options.callback_group = callback_group;
```

`publish()` returns the snapshot descriptor and throws on invalid geometry, mismatched cell counts, allocation failures, or exhausted fixed capacity. Malformed metadata and overwritten snapshots are dropped before delivery. Exceptions from application callbacks retain normal executor behavior.

`close()` releases the endpoint. Publisher accessors expose `metadata_topic()`, `metadata_publisher()`, `shm_name()`, and ring dimensions. Subscriber accessors expose `metadata_topic()` and `subscription()`. Received messages remain valid after the endpoint closes.

## Relays

`ShmOccupancyGridRelayComponent` and `ShmCostmapRelayComponent` connect existing ROS publishers and subscribers to SHM. Each supports `common.direction: ros_to_shm` or `shm_to_ros`. They are registered as `shm_nav_transport::<class name>` components and also available as standalone executables.

```bash
ros2 run shm_nav_transport shm_occupancy_grid_relay --ros-args \
  -p common.input_topic:=/map -p common.output_topic:=/shared_map

ros2 run shm_nav_transport shm_costmap_relay --ros-args \
  -p common.direction:=shm_to_ros \
  -p common.input_topic:=/global_costmap/costmap \
  -p common.output_topic:=/visualization/costmap_raw
```

The first example produces `/shared_map/_shm`. The second consumes `/global_costmap/costmap/_shm` and publishes ordinary `nav2_msgs/msg/Costmap` messages.

```bash
ros2 launch shm_nav_transport shm_occupancy_grid_relay.launch.py \
  input_topic:=/map output_topic:=/shared_map
```

The costmap equivalent is `shm_costmap_relay.launch.py`. Both launch files accept `direction`, `input_topic`, and `output_topic`. Components can also be loaded into an existing container.

| Parameters | Defaults |
| --- | --- |
| `common.direction` | `ros_to_shm` |
| `common.input_topic` | `map` / `costmap` |
| `common.output_topic` | Input topic for ROS → SHM; `map_ros` / `costmap_ros` for SHM → ROS |
| `ros_qos.reliable`, `ros_qos.transient_local`, `ros_qos.depth` | `true`, `true`, `1` |
| `shm_qos.reliable`, `shm_qos.transient_local`, `shm_qos.depth` | `true`, `true`, `1` |
| `shm.slot_count`, `shm.slot_size_bytes`, `shm.allow_resize` | `8`, `0`, `true` |
| `shm.name_prefix` | `ros2_shm_nav_relay` |

Ring parameters apply to ROS → SHM. An empty `common.output_topic` selects the automatic default. Parameters are read at startup. A [parameter file](config/relays.yaml) provides a complete example.

Relays preserve complete messages and do not reconstruct incremental updates. To relay Nav2's standard raw output, subscribe to its `costmap_raw` topic and set that costmap's `always_send_full_costmap: true`. The direct Nav2 exporter provides access to the completed grid without a relay subscription.

Configure each side's QoS to match its peers. Connecting both directions back into the same source creates a feedback loop; use separate output topics for reverse relays. Loading a relay in a producer's process permits composition, but does not by itself guarantee intra-process delivery.
