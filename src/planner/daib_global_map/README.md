# DAIB observation-aware maps

This ROS1 package keeps the safety map and the reconstruction map in their
assigned coordinate domains:

```text
laser_livox --timestamped PX4 transform--> map local observation map --> EGO
camera_init --session alignment----------> mission_map global observation map
```

The local map retains occupied voxels after they leave the current LiDAR field
of view. An obstacle is cleared only when later rays traverse its voxel. The
shell between known free and unknown space remains available as a diagnostic
cloud, but is disabled in EGO's default cost cloud: a one-voxel shell around
sparse rays is narrower than EGO's inflation radius and can close the observed
corridor itself. Configurable floor and ceiling planes remain active.

The global map is deliberately separate. It supplies low-rate mission-map
visualization and the occupancy/free/unknown basis for a future global route
planner. It is not connected directly to EGO, because a SLAM relocalization or
loop-closure correction must not jump an active PX4-map trajectory.

The demonstration launch publishes identity `map -> mission_map` and
`mission_map -> camera_init` transforms only so both map domains can be shown
in one RViz session. Disable those static transforms when a real alignment
manager owns either relation. Topic frame checks still prevent the global cost
cloud from entering EGO.

## Topics

Local inputs:

| Topic | Frame | Meaning |
|---|---|---|
| `/daib_px4/planning_cloud` | `map` | Timestamped current LiDAR endpoints |
| `/daib_px4/planning_origin` | `map` | LiDAR origin with the exact same stamp |

Local outputs:

| Topic | Consumer |
|---|---|
| `/daib_map/local/occupied` | RViz diagnostics |
| `/daib_map/local/known_free` | RViz diagnostics |
| `/daib_map/local/unknown_boundary` | RViz diagnostics |
| `/daib_map/local/cost_cloud` | EGO grid map |
| `/daib_map/local/state` | Watchdog |
| `/daib_map/local/stats` | Resource/coverage telemetry |

Global inputs default to `/cloud_registered` and `/aft_mapped_to_init` in
`camera_init`. Outputs use `mission_map` under `/daib_map/global/*`.

`stats.data` fields are:

```text
[epoch, allocated_voxels, free_voxels, occupied_voxels,
 integrated_rays, rejected_rays, storage_bytes,
 published_occupied, published_unknown_boundary, published_cost]
```

## Launch

Both maps without EGO:

```bash
roslaunch daib_global_map observation_maps.launch
```

The formal Indoor3 entry point starts both maps and feeds only the local cost
cloud to EGO:

```bash
roslaunch ego_planner indoor3_px4_local.launch
```

The local source is FAST-LIVO2's uniformly capped, voxel-downsampled current
scan on `/daib_slam/planning_cloud_lidar`. It retains the LiDAR-frame geometry
and scan time; it does not relabel `camera_init` world points as `map` points.

## Resource defaults

The compact cell is 8 bytes. Default allocation is:

| Map | Geometry | Voxels | Core storage |
|---|---:|---:|---:|
| local | 40 x 40 x 6 m at 0.25 m | 614,400 | 4.69 MiB |
| global | 80 x 80 x 8 m at 0.5 m | 409,600 | 3.13 MiB |

The node samples each input cloud while decoding it, discards point vectors
after integration, caps ray work, uses a subscriber queue of one, avoids
building output clouds with no subscribers, and updates the global map at only
2 Hz. `/Laser_map` remains the high-detail display/export product and is not
duplicated inside this cost-map package.

## Safety and current boundary

- The local map requires exact cloud/origin synchronization by default.
- The restored SLAM baseline timestamps global cloud and odometry at publish
  time, so the non-control global display path permits a bounded 0.1 s match.
- `mission_map == camera_init` is only an explicit session-zero alignment for
  the demonstration. The global node ignores duplicate simulated-clock stamps,
  but detects timestamp rollback and bounded-interval pose jumps, freezes the
  old map, and reports `SLAM_DISCONTINUITY`.
  Recovery requires establishing a new alignment and restarting the node; it
  never silently mixes two SLAM coordinate sessions.
- Global A*/Theta*, `mission_map -> map` transform revisions, submap pose-graph
  correction, and active-trajectory invalidation are not implemented here yet.
- A historical map covers previously observed static blind spots. It cannot
  detect a new obstacle that no sensor has ever observed.
