"""Nav2 first-goal stack using external SLAM Toolbox localization."""

from pathlib import Path

from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    directory = Path(__file__).resolve().parent
    baseline = directory.parents[2] / (
        "outputs/tower2_world_v2/maps/20261216_141104_241199_encoder_on.yaml"
    )
    if not baseline.is_file():
        raise FileNotFoundError(f"Peta baseline tidak ditemukan: {baseline}")
    parameters = str(directory / "nav2_params.yaml")
    common = {"use_sim_time": True}
    servers = [
        Node(
            package="nav2_map_server", executable="map_server", name="map_server",
            parameters=[common, {
                "yaml_filename": str(baseline),
                "topic_name": "/nav2/baseline_map",
                "frame_id": "map",
            }], output="screen",
        ),
        Node(
            package="nav2_planner", executable="planner_server", name="planner_server",
            parameters=[parameters, common], output="screen",
        ),
        Node(
            package="nav2_controller", executable="controller_server", name="controller_server",
            parameters=[parameters, common], output="screen",
        ),
        Node(
            package="nav2_bt_navigator", executable="bt_navigator", name="bt_navigator",
            parameters=[parameters, common, {
                "default_nav_to_pose_bt_xml": str(directory / "first_goal.xml"),
            }], output="screen",
        ),
    ]
    manager = Node(
        package="nav2_lifecycle_manager", executable="lifecycle_manager",
        name="lifecycle_manager_navigation", output="screen",
        parameters=[common, {
            "autostart": True,
            "node_names": ["map_server", "planner_server", "controller_server", "bt_navigator"],
        }],
    )
    return LaunchDescription([*servers, manager])
