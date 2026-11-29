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
    sim_params = {"use_sim_time": use_sim_time}
    return LaunchDescription([
        DeclareLaunchArgument("solver_backend", default_value="ipopt"),
        DeclareLaunchArgument("codegen", default_value="false"),
        DeclareLaunchArgument("control_rate_hz", default_value="0.0"),
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("transport_delay_s", default_value="0.0"),
        DeclareLaunchArgument("goal_pos_tol", default_value="0.05"),
        DeclareLaunchArgument("goal_yaw_tol", default_value="0.08"),
        DeclareLaunchArgument("goal_reengage_factor", default_value="1.5"),
        DeclareLaunchArgument("d_hat_lpf_cutoff_hz", default_value="1.0"),
        DeclareLaunchArgument("d_hat_lpf_alpha", default_value="0.0"),
        DeclareLaunchArgument("d_hat_max", default_value="0.0"),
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
    ])
