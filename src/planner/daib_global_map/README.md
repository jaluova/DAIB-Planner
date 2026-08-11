# DAIB observation-aware maps

This optional ROS1 package retains occupied, free and unknown voxels across
successive observations. It is independent of PX4, MAVROS and simulator
coordinates.

The production GPS-less local-planning path does not start this package. EGO
consumes `/daib_explorer/planning_cloud` directly in `camera_init`. Keeping the
observation map separate prevents experimental long-term map behavior from
changing the validated local collision map.

## Coordinate contract

The local map defaults to:

```text
/cloud_registered + /aft_mapped_to_init
  (camera_init) -> observation_map_node -> /daib_map/local/*
```

The optional global map accepts the same continuous `camera_init` inputs and
can publish in `mission_map` when an explicit session alignment is available.
Loop-closure corrections must not be fed into an active EGO trajectory; local
planning remains in continuous `camera_init` coordinates.

## Launch

Run either map explicitly:

```bash
roslaunch daib_global_map local_observation_map.launch
roslaunch daib_global_map global_observation_map.launch
```

Run both for mapping experiments:

```bash
roslaunch daib_global_map observation_maps.launch
```

The node bounds voxel allocation, samples input clouds while decoding, caps
ray work, uses a subscriber queue of one and skips output construction when a
topic has no subscribers. A timestamp rollback or configured odometry jump can
latch the global map in `SLAM_DISCONTINUITY`; recovery requires a new session
alignment and node restart.
