"""Lance tout : /scan, SLAM, Nav2, RViz et l'exploration. Isaac Sim doit être sur Play."""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

# Empreinte du Nova Carter autour de base_link (m) : le châssis est surtout en arrière.
FOOTPRINT = "[[0.14, 0.25], [0.14, -0.25], [-0.607, -0.25], [-0.607, 0.25]]"


def adapt(node):
    """Adapte les paramètres Nav2 par défaut au Nova Carter."""
    if isinstance(node, list):
        return [adapt(v) for v in node]
    if not isinstance(node, dict):
        return node
    out = {}
    for key, value in node.items():
        if key == "robot_radius":
            out["footprint"] = FOOTPRINT
        elif key in ("robot_base_frame", "base_frame_id", "base_frame"):
            out[key] = "base_link"
        elif key == "odom_topic":
            out[key] = "/chassis/odom"
        elif key == "use_sim_time" or key == "consider_footprint":
            out[key] = True
        else:
            out[key] = adapt(value)
    return out


def tune(params):
    """Réglages pour les passages étroits et une simulation plus lente que le temps réel."""
    controller = params["controller_server"]["ros__parameters"]
    controller["controller_frequency"] = 10.0
    controller["FollowPath"].update({"model_dt": 0.1, "time_steps": 28})
    # Compte aussi la rotation comme un progrès, et laisse plus de temps.
    controller["progress_checker"] = {
        "plugin": "nav2_controller::PoseProgressChecker",
        "required_movement_radius": 0.2,
        "required_movement_angle": 0.3,
        "movement_time_allowance": 20.0,
    }
    for name in ("local_costmap", "global_costmap"):
        params[name][name]["ros__parameters"]["inflation_layer"]["inflation_radius"] = (
            0.70  # > rayon circonscrit (0,66 m)
        )
    return params


def nav2_params():
    default = os.path.join(
        get_package_share_directory("nav2_bringup"), "params", "nav2_params.yaml"
    )
    with open(default) as f:
        params = tune(adapt(yaml.safe_load(f)))
    with tempfile.NamedTemporaryFile("w", suffix=".yaml", delete=False) as f:
        yaml.safe_dump(params, f)
    return f.name


def include(package, path, arguments):
    source = os.path.join(get_package_share_directory(package), "launch", path)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(source), launch_arguments=arguments.items()
    )


def generate_launch_description():
    share = get_package_share_directory("navigation")
    sim = {"use_sim_time": True}
    rviz_config = os.path.join(
        get_package_share_directory("nav2_bringup"), "rviz", "nav2_default_view.rviz"
    )
    return LaunchDescription(
        [
            Node(
                package="pointcloud_to_laserscan",
                executable="pointcloud_to_laserscan_node",
                remappings=[
                    ("cloud_in", "/front_3d_lidar/lidar_points"),
                    ("scan", "/scan"),
                ],
                parameters=[
                    {
                        "target_frame": "front_3d_lidar",
                        "min_height": -0.4,
                        "max_height": 0.5,
                        "range_min": 0.05,
                        **sim,
                    }
                ],
            ),
            include(
                "slam_toolbox",
                "online_async_launch.py",
                {
                    "use_sim_time": "true",
                    "slam_params_file": os.path.join(
                        share, "config", "slam_params.yaml"
                    ),
                },
            ),
            include(
                "nav2_bringup",
                "navigation_launch.py",
                {"use_sim_time": "true", "params_file": nav2_params()},
            ),
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=["-d", rviz_config],
                parameters=[sim],
            ),
            Node(
                package="navigation",
                executable="navigation",
                output="screen",
                parameters=[sim],
            ),
            Node(
                package="perception",
                executable="perception_node",
                output="screen",
                parameters=[sim],
            ),
        ]
    )
