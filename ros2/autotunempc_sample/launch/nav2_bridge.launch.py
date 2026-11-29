from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare("autotunempc_sample"),
        "config",
        "mpc_params.yaml",
    ])
    use_sim_time = LaunchConfiguration("use_sim_time")
    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        Node(
            package="autotunempc_sample",
            executable="planner_node",
            name="planner",
            parameters=[params, {
                "use_sim_time": use_sim_time,
                "costmap_topic": "/local_costmap/costmap",
            }],
            output="screen",
        ),
        Node(
            package="autotunempc_sample",
            executable="mpc_node",
            name="mpc_controller",
            parameters=[params, {
                "use_sim_time": use_sim_time,
                "cmd_vel_topic": "/cmd_vel_nav",
            }],
            output="screen",
        ),
    ])
