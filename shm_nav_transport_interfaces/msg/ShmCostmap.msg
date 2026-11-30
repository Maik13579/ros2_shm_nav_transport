# Complete costmap snapshot; cells are unsigned uint8 bytes in shared memory.
std_msgs/Header header
nav2_msgs/CostmapMetaData metadata
shm_transport_interfaces/ShmPayload payload
