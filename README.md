# R.A.I.S — Robot search and follow

[![ci](https://github.com/eiffis/R.A.I.S/actions/workflows/ci.yml/badge.svg)](https://github.com/eiffis/R.A.I.S/actions/workflows/ci.yml)

A ROS 2 robot that explores an unknown warehouse in simulation, and will then find a target with its camera and follow it.

## Demo

**Finding a person and following them** (3× speed)

The robot explores, spots a person with its camera, and drives towards them. The green box is the YOLO detection.

<img src="docs/follow.gif" alt="Camera view: the robot approaches a detected person" width="520">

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
| Target following | Working: keeps about 1.5 m from the person, resumes exploring if they are lost |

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
    PER -->|/detections| EXP
    P2L -->|/scan| EXP
```

`navigation_node` is the part written for this project. Once per second, when it has no active goal, it:

1. finds the frontier cells of the map: free cells next to unknown space and not next to a wall;
2. groups neighbouring cells and ignores groups smaller than 8 cells, which are mostly noise;
3. sends the nearest remaining group to Nav2 as a goal.

When `perception_node` reports a person, `navigation_node` switches to following:

1. it keeps the largest box, usually the closest person, and turns its centre into a bearing with the camera intrinsics;
2. it reads the distance in `/scan`, in the middle half of the box;
3. it converts the position into the `map` frame with TF;
4. it sends Nav2 a goal 1.5 m in front of the person, and only sends a new one when the person has moved.

If no person has been seen for 3 s, it goes back to exploring.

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

This single launch file starts the laser scan conversion, SLAM Toolbox, Nav2, RViz, the perception node and the exploration node. It loads the default Nav2 parameters and adapts them to the Nova Carter (footprint, topics, controller rate).

The perception node is started by the same launch file.

If you press **Stop** in Isaac Sim, restart the launch file: the simulation clock goes back to zero and the ROS nodes reject the older transforms. Use **Pause** instead.

## Docker

The `Dockerfile` builds the whole workspace on top of `ros:jazzy`: the ROS dependencies, ONNX Runtime and both packages. You still need Isaac Sim and the model on the host.

```bash
docker build -t rais .
docker run --rm -it --network host -v ~/models:/root/models rais
```

`--network host` lets the ROS 2 nodes in the container talk to Isaac Sim running on the host. The model is mounted from `~/models`, as in the [Model](#model) section.

RViz does not work in the container, which has no display: it exits at start and the other nodes keep running. To see the map and the robot, run RViz on the host. With `--network host` it should see the topics of the container.

To run the unit tests in the image:

```bash
docker run --rm rais bash -c '. /opt/ros/jazzy/setup.bash && cd /ws && colcon test --packages-select navigation perception --ctest-args -R "test_frontier|test_nms" && colcon test-result --verbose'
```

## Known limitations

- The robot can still get stuck in tight spaces, for example near the trailer in the warehouse scene.
- Obstacles outside the height band of the laser scan are not seen.
- Frontiers are chosen by straight-line distance, not by path length.
- The list of rejected frontiers is never cleared.
- Distant or partly hidden people are often missed: the image is scaled down to 640 pixels.
- With several people in view, the target is the one with the largest box, so it can change.
- The bearing uses a simple pinhole model, although the camera image is wide-angle.

## Next steps

1. Run the detector on the GPU.
2. Follow a person who walks: the people in the scene are still in a T-pose.
3. Keep following the same person when several are visible.
