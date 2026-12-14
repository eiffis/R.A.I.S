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

**Person detection on the front camera** (YOLO11n)

<img src="docs/detection.jpg" alt="Camera image with green boxes around the detected people" width="520">

## Status

| Feature | State |
|---|---|
| SLAM mapping (SLAM Toolbox) | Working |
| Frontier exploration with Nav2 | Working, still being tuned |
| Person detection (YOLO11n) | Working, on CPU |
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
    SIM -->|left camera image| PER[perception_node]
    PER -->|/detections| OUT[not used yet]
```

`navigation_node` is the part written for this project. Once per second, when it has no active goal, it:

1. finds the frontier cells of the map: free cells next to unknown space and not next to a wall;
2. groups neighbouring cells and ignores groups smaller than 8 cells, which are mostly noise;
3. sends the nearest remaining group to Nav2 as a goal.

A frontier that was reached, that Nav2 could not reach, or that took more than 90 s is not proposed again. Path planning and obstacle avoidance are left to Nav2.

The frontier detection (`include/navigation/frontier.hpp`) does not depend on ROS.

`perception_node` runs YOLO11n with ONNX Runtime on the left front camera. It publishes the people it finds on `/detections` (`vision_msgs/Detection2DArray`) and an annotated image on `/detections/image`. The detector itself (`include/perception/detector.hpp`) does not depend on ROS.

## Requirements

- ROS 2 Jazzy
- NVIDIA Isaac Sim with the ROS 2 bridge and a Nova Carter robot

```bash
sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
                 ros-jazzy-slam-toolbox ros-jazzy-pointcloud-to-laserscan \
                 ros-jazzy-vision-msgs libopencv-dev
```

The simulation must publish `/clock`, `/tf`, `/chassis/odom`, `/front_3d_lidar/lidar_points` and `/front_stereo_camera/left/image_raw`, and listen to `/cmd_vel`.

### ONNX Runtime

The perception package expects the ONNX Runtime 1.32.0 release in `~/onnxruntime`:

```bash
cd ~
curl -LO https://github.com/microsoft/onnxruntime/releases/download/v1.32.0/onnxruntime-linux-x64-1.32.0.tgz
tar xzf onnxruntime-linux-x64-1.32.0.tgz
mv onnxruntime-linux-x64-1.32.0 onnxruntime
```

### Model

The model is not part of this repository. Export it to `~/models/yolo11n.onnx`:

```bash
python3 -m venv ~/yolo-export
~/yolo-export/bin/pip install ultralytics onnx
mkdir -p ~/models && cd ~/models
~/yolo-export/bin/yolo export model=yolo11n.pt format=onnx imgsz=640
```

Ultralytics YOLO11 models are distributed under the AGPL-3.0 licence.

## Run

Start the simulation and press **Play**, then:

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select navigation perception
source install/setup.bash
ros2 launch navigation explore.launch.py
```

This single launch file starts the laser scan conversion, SLAM Toolbox, Nav2, RViz and the exploration node. It loads the default Nav2 parameters and adapts them to the Nova Carter (footprint, topics, controller rate).

The perception node is started separately, in another terminal:

```bash
source install/setup.bash
ros2 run perception perception_node --ros-args -p use_sim_time:=true
```

## Known limitations

- The robot can still get stuck in tight spaces, for example near the trailer in the warehouse scene.
- Obstacles outside the height band of the laser scan are not seen.
- Frontiers are chosen by straight-line distance, not by path length.
- The list of rejected frontiers is never cleared.
- Distant or partly hidden people are often missed: the image is scaled down to 640 pixels.

## Next steps

1. Follow behaviour: turn towards the detected person and keep a fixed distance.
2. Run the detector on the GPU.
