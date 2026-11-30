# ROS 2 Shared-Memory Navigation Transport

Shared-memory transport for ROS 2 occupancy grids and Nav2 costmaps, with C++ and Python APIs, RViz displays, and Nav2 costmap layers.

Grid cells stay in POSIX shared memory. ROS topics carry the header, grid geometry, and a descriptor identifying a completed snapshot. Subscribers copy that snapshot into an owned ROS message. The [shared-memory core](https://github.com/Maik13579/ros2_shm_transport) manages allocation, configurable ring buffers, and sequence validation.

| Package | Purpose |
| --- | --- |
| [shm_nav_transport_interfaces](shm_nav_transport_interfaces/README.md) | Occupancy-grid and costmap metadata messages |
| [shm_nav_transport](shm_nav_transport/README.md) | Typed C++ endpoints and composable relays |
| [shm_nav_transport_py](shm_nav_transport_py/README.md) | Typed Python publishers and subscribers |
| [shm_nav_transport_rviz](shm_nav_transport_rviz/README.md) | RViz map and costmap displays |
| [nav2_shm_costmap](nav2_shm_costmap/README.md) | Nav2 receiving layers and final-costmap exporters |
| [shm_nav_transport_test](shm_nav_transport_test/README.md) | Cross-language and plugin integration coverage |

An occupancy grid describes occupancy: `-1` means unknown and `0..100` expresses occupancy. A costmap describes navigation cost: `0` is free, `1..252` are increasing costs, `253` is inscribed, `254` is lethal, and `255` is unknown. Both have one byte per cell; their meanings differ.

For a base topic `map`, metadata is published on `map/_shm`. An explicit `/_shm` topic is also accepted. The default QoS is reliable, transient local, KEEP_LAST(1), so a late subscriber can receive the latest snapshot while its publisher remains alive.

Each publisher owns a separate allocation, including publishers using the same topic. Readers never block writers. A snapshot overwritten during copying is dropped; another metadata message can provide a newer snapshot. Retention is bounded by the publisher's ring size, and delivery of every grid is not guaranteed.

All participants must share the same POSIX shared-memory namespace and have permission to open the allocation. Container deployments must expose the same shared-memory namespace. Metadata is transported through ROS; cell data is local to the host.

The core repository is included as the top-level `ros2_shm_transport` submodule. Packages depend on its ROS packages through ordinary package dependencies.

Licensed under [Apache 2.0](LICENSE). Maintainer: Maik Knof.
