# DAIB Planner

This repository provides the local trajectory-planning stage of the DAIB
GPS-less UAV pipeline. The production path stays in FAST-LIVO2's continuous
`camera_init` frame:

```text
/aft_mapped_to_init
/daib_explorer/planning_cloud
/daib_explorer/goal
        -> daib_ego_bridge + EGO-Planner
        -> /daib_ego/position_cmd
```

Start the complete planning stage with:

```bash
roslaunch ego_planner daib_single_uav.launch
```

Or start LIVO, Explorer and Planner together:

```bash
roslaunch ego_planner daib_gpsless_pipeline.launch
```

Neither launch starts PX4, MAVROS, XTDrone, a simulator or a flight
controller. `/daib_ego/position_cmd` is the sole controller-facing boundary;
a DJI or PX4 adapter belongs after this topic and must provide arming, command
timeout and emergency-stop behavior.

## Retained planning improvements

- finite-value, frame and freshness validation for odometry and goals;
- configurable odometry/cloud watchdogs and latched planning faults;
- bounded initial/replanning attempts with diagnostic state transitions;
- configurable yaw-rate limiting in the trajectory server;
- smooth active-trajectory refresh with odometry re-anchoring on material
  tracking error;
- map and altitude bounds relative to the first valid odometry sample;
- an optional observation-aware voxel-map package for mapping experiments.

The upstream `uav_simulator` packages remain in the source tree because they
provide shared ROS messages and preserve upstream EGO-Swarm build structure.
They are not part of the DAIB launch path.

## Build

Build in a ROS Noetic catkin workspace. On ARM64 use one worker first:

```bash
catkin_make -DCMAKE_BUILD_TYPE=Release -j1
source devel/setup.bash
```

See [docs/DAIB_INTEGRATION.md](docs/DAIB_INTEGRATION.md) for the runtime
contract and validation sequence.

This fork is based on
[ZJU-FAST-Lab/ego-planner-swarm](https://github.com/ZJU-FAST-Lab/ego-planner-swarm).
