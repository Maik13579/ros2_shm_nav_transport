# shm_nav_transport_test

Integration coverage for the navigation transport packages. A standalone C++ peer exchanges real ROS metadata and shared-memory cell arrays with Python endpoints in separate processes.

Coverage includes both directions for occupancy grids and costmaps, signed unknown occupancy, all 256 raw cost values, retained delivery, metadata preservation, ring wraparound, and resizing. Nav2 integration exercises plugin loading, deferred costmap updates, raw-cost preservation, occupancy interpretation, geometry changes, reset, lifecycle resubscription, rolling-window transforms, and final-filter export in both formats.

Relay integration covers both message types through ROS → SHM → ROS, including retained delivery, resizing, wraparound, and owned output lifetimes.

A separate RViz plugin check loads both display classes without an interactive window. Costmap palette conversion is checked independently of rendering.

The process peer accepts a message kind, role, and topic. Its line protocol uses `READY` to announce initialization and `QUIT` to release resources. Each process owns its ROS node and shared-memory endpoints; the Python harness keeps a producer alive while checking retained snapshots.
