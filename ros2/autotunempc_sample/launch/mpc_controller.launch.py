from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([
        FindPackageShare("autotunempc_sample"),
        "config",
        "mpc_params.yaml",
    ])
    rviz_config = PathJoinSubstitution([
        FindPackageShare("autotunempc_sample"),
        "rviz",
        "mpc_controller.rviz",
    ])
    urdf_file = PathJoinSubstitution([
        FindPackageShare("autotunempc_sample"),
        "urdf",
        "robot.urdf",
    ])
    solver_backend = LaunchConfiguration("solver_backend")
    codegen = LaunchConfiguration("codegen")
    control_rate_hz = LaunchConfiguration("control_rate_hz")
    use_sim_time = LaunchConfiguration("use_sim_time")
    transport_delay_s = LaunchConfiguration("transport_delay_s")
    goal_pos_tol = LaunchConfiguration("goal_pos_tol")
    goal_yaw_tol = LaunchConfiguration("goal_yaw_tol")
    goal_reengage_factor = LaunchConfiguration("goal_reengage_factor")
    d_hat_lpf_cutoff_hz = LaunchConfiguration("d_hat_lpf_cutoff_hz")
    d_hat_lpf_alpha = LaunchConfiguration("d_hat_lpf_alpha")
    d_hat_max = LaunchConfiguration("d_hat_max")
    rviz = LaunchConfiguration("rviz")
    publish_robot_description = LaunchConfiguration("publish_robot_description")
    sim_params = {"use_sim_time": use_sim_time}
    return LaunchDescription([
        DeclareLaunchArgument("solver_backend", default_value="ipopt"),
        DeclareLaunchArgument("codegen", default_value="false"),
        DeclareLaunchArgument("control_rate_hz", default_value="0.0"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("transport_delay_s", default_value="0.0"),
        DeclareLaunchArgument("goal_pos_tol", default_value="0.035"),
        DeclareLaunchArgument("goal_yaw_tol", default_value="0.08"),
        DeclareLaunchArgument("goal_reengage_factor", default_value="1.5"),
        DeclareLaunchArgument("d_hat_lpf_cutoff_hz", default_value="1.0"),
        DeclareLaunchArgument("d_hat_lpf_alpha", default_value="0.0"),
        DeclareLaunchArgument("d_hat_max", default_value="0.0"),
        DeclareLaunchArgument("rviz", default_value="false"),
        DeclareLaunchArgument("publish_robot_description", default_value=rviz),
        Node(
            package="autotunempc_sample",
            executable="planner_node",
            name="planner",
            parameters=[params, sim_params],
            output="screen",
        ),
        Node(
            package="autotunempc_sample",
            executable="mpc_node",
            name="mpc_controller",
            parameters=[params, sim_params, {
                "solver_backend": solver_backend,
                "codegen": codegen,
                "control_rate_hz": control_rate_hz,
                "transport_delay_s": transport_delay_s,
                "goal_pos_tol": goal_pos_tol,
                "goal_yaw_tol": goal_yaw_tol,
                "goal_reengage_factor": goal_reengage_factor,
                "d_hat_lpf_cutoff_hz": d_hat_lpf_cutoff_hz,
                "d_hat_lpf_alpha": d_hat_lpf_alpha,
                "d_hat_max": d_hat_max,
            }],
            output="screen",
        ),
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            parameters=[sim_params, {
                "robot_description": ParameterValue(Command(["cat ", urdf_file]), value_type=str),
            }],
            condition=IfCondition(publish_robot_description),
            output="screen",
        ),
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            arguments=["-d", rviz_config],
            parameters=[sim_params],
            condition=IfCondition(rviz),
            output="screen",
        ),
    ])
