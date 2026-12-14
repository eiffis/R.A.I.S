# R.A.I.S — Robot search and follow

A ROS 2 robot that explores an unknown warehouse in simulation, and will then find a target with its camera and follow it.

## Demo

**Mapping and path planning, seen in RViz** (2× speed)

The map fills in as the robot drives, and Nav2 plans a path around the obstacle.

<img src="docs/nav2_rviz.gif" alt="RViz view: the map, the costmaps and the path planned by Nav2" width="520">

The next recordings are top views of the simulation in Isaac Sim.

**Going around a parked forklift** (3× speed)

<img src="docs/obstacle_avoidance.gif" alt="The robot drives around a parked forklift" width="520">

**Driving across the warehouse** (2× speed)

<img src="docs/exploration.gif" alt="The robot drives across the warehouse floor" width="520">

## Status

| Feature | State |
|---|---|
| SLAM mapping (SLAM Toolbox) | Working |
| Frontier exploration with Nav2 | Working, still being tuned |
| Target detection (YOLO) | Not started |
| Target following | Not started |

## How it works

```mermaid
flowchart LR
    SIM[Isaac Sim<br/>Nova Carter] -->|3D point cloud| P2L[pointcloud_to_laserscan]
    P2L -->|/scan| SLAM[slam_toolbox]
    P2L -->|/scan| NAV2[Nav2]
    SIM -->|odometry, TF| SLAM
    SIM -->|/chassis/odom| NAV2
    SLAM -->|/map| EXP[navigation_node]
    SLAM -->|/map| NAV2
    EXP -->|NavigateToPose goal| NAV2
    NAV2 -->|/cmd_vel| SIM
```

`navigation_node` is the part written for this project. Once per second, when it has no active goal, it:

1. finds the frontier cells of the map: free cells next to unknown space and not next to a wall;
2. groups neighbouring cells and ignores groups smaller than 8 cells, which are mostly noise;
3. sends the nearest remaining group to Nav2 as a goal.

A frontier that was reached, that Nav2 could not reach, or that took more than 90 s is not proposed again. Path planning and obstacle avoidance are left to Nav2.

The frontier detection (`include/navigation/frontier.hpp`) does not depend on ROS.

## Requirements

- ROS 2 Jazzy
- NVIDIA Isaac Sim with the ROS 2 bridge and a Nova Carter robot

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
                 ros-jazzy-slam-toolbox ros-jazzy-pointcloud-to-laserscan
```

The simulation must publish `/clock`, `/tf`, `/chassis/odom` and `/front_3d_lidar/lidar_points`, and listen to `/cmd_vel`.

## Run

Start the simulation and press **Play**, then:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select navigation
source install/setup.bash
ros2 launch navigation explore.launch.py
```

This single launch file starts the laser scan conversion, SLAM Toolbox, Nav2, RViz and the exploration node. It loads the default Nav2 parameters and adapts them to the Nova Carter (footprint, topics, controller rate).

## Known limitations

- The robot can still get stuck in tight spaces, for example near the trailer in the warehouse scene.
- Obstacles outside the height band of the laser scan are not seen.
- Frontiers are chosen by straight-line distance, not by path length.
- The list of rejected frontiers is never cleared.

## Next steps

1. Perception node: run YOLO on the front camera and publish the detections.
2. Follow behaviour: turn towards the target and keep a fixed distance.
