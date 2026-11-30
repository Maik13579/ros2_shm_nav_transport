# nav2_shm_costmap

Nav2 layers that receive complete grid snapshots through shared memory:

- `nav2_shm_costmap::ShmOccupancyGridLayer` converts occupancy values using Nav2's static-layer rules.
- `nav2_shm_costmap::ShmCostmapLayer` applies raw navigation costs without occupancy conversion.

```yaml
global_costmap:
  global_costmap:
    ros__parameters:
      global_frame: map
      robot_base_frame: base_link
      track_unknown_space: true
      lethal_cost_threshold: 100
      unknown_cost_value: 255
      trinary_costmap: true
      use_maximum: false
      plugins: [shared_map, inflation_layer]
      shared_map:
        plugin: nav2_shm_costmap::ShmOccupancyGridLayer
        map_topic: /map
        map_subscribe_transient_local: true
        metadata_reliable: true
      inflation_layer:
        plugin: nav2_costmap_2d::InflationLayer
        inflation_radius: 0.55
```

For raw costs, change the plugin to `nav2_shm_costmap::ShmCostmapLayer` and `map_topic` to `/costmap`. The topic parameter accepts a base topic or explicit `/_shm` metadata topic.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `enabled` | `true` | Enable cost contributions |
| `map_topic` | `map` / `costmap` | Occupancy-grid / costmap source |
| `map_subscribe_transient_local` | `true` | Receive a retained metadata snapshot |
| `metadata_reliable` | `true` | Reliable metadata subscription |
| `footprint_clearing_enabled` | `false` | Static-layer footprint clearing |
| `subscribe_to_updates` | `false` | Must remain false; sources publish full snapshots |

Nav2's parent costmap parameters control merging (`use_maximum`) and occupancy interpretation (`track_unknown_space`, `lethal_cost_threshold`, `unknown_cost_value`, `trinary_costmap`). Occupancy interpretation parameters do not alter raw costmap values. Static-layer transform handling and reset behavior are reused.

The metadata callback copies and validates a snapshot, then stores it as pending. If several arrive before the next costmap cycle, the newest received valid snapshot replaces the pending one. `updateBounds()` applies it to the layer and marks the full grid dirty. Nav2 then calls `updateCosts()` to merge the affected region into its master costmap. Receipt of metadata does not directly trigger a Nav2 cycle.

For a fixed costmap, the input must use its global frame and an axis-aligned origin. Grid geometry sets the master costmap's geometry, as with a static layer; fixed-map layers must agree on geometry. Rolling costmaps retain their window geometry and use TF to sample the source map. Rotated grid origins are rejected. Deactivation stops subscriptions; activation resubscribes and allows retained delivery. A reset reuses the last valid layer snapshot.

The plugin uses the publisher's ring configuration. It does not allocate a ring or require its own ring-size parameter. Rejected snapshots leave the last valid map intact. A publisher must remain alive for late subscribers to access its retained snapshot.

A complete configuration example is available in [config/shm_layers.yaml](config/shm_layers.yaml).

## Final-costmap exporters

`nav2_shm_costmap::ShmCostmapPublisher` exports the complete master grid with raw costs. `nav2_shm_costmap::ShmOccupancyGridPublisher` exports the same grid using Nav2's cost-to-occupancy visualization conversion. The translated output is not a reconstruction of occupancy probabilities.

Place one exporter **last in `filters`**, after any keepout or other costmap filters. Ordinary plugins run before filters; placing an exporter in `plugins` can expose an intermediate grid. The exporter checks its placement. Choose one output format for each costmap; both SHM RViz displays can visualize their corresponding format.

```yaml
filters: [shared_output]
shared_output:
  plugin: nav2_shm_costmap::ShmCostmapPublisher
  topic: /global_costmap/costmap
  publish_frequency: 5.0
  slot_count: 4
  slot_size_bytes: 0
  allow_resize: true
```

Configure a separate instance under the local costmap with `topic: /local_costmap/costmap`. Output metadata then appears on `/global_costmap/costmap/_shm` and `/local_costmap/costmap/_shm`. The plugin exports snapshots without modifying costs or adding update bounds. It does not require a ROS costmap subscription.

`publish_frequency` limits exports during Nav2 update cycles; zero publishes every eligible cycle. Bounds indicate a recomputed region and do not guarantee that cell values changed. Publication is synchronous and adds a shared-memory copy to that cycle. `slot_count`, `slot_size_bytes`, and `allow_resize` configure the publisher's ring. Output QoS is reliable, transient local, KEEP_LAST(1). Activation permits publication; deactivation pauses it. Export failures are logged and do not mark the navigation costmap stale.
