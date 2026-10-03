from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    package_share = FindPackageShare("mpc_controller")
    uav_config = PathJoinSubstitution([package_share, "config", "uav.yaml"])
    trajectory_config = PathJoinSubstitution([
        package_share, "config", "trajectory.yaml"
    ])
    mpc_config = PathJoinSubstitution([package_share, "config", "mpc.yaml"])
    all_configs = [uav_config, trajectory_config, mpc_config]
    rotor_topic = "/world/default/model/x500_0/joint_state"
    return LaunchDescription([
        DeclareLaunchArgument("use_gazebo_rotor_feedback", default_value="false"),
        Node(
            package="ros_gz_bridge",
            executable="parameter_bridge",
            arguments=[rotor_topic + "@sensor_msgs/msg/JointState[gz.msgs.Model"],
            remappings=[(rotor_topic, "gazebo_rotor_joint_state")],
            condition=IfCondition(LaunchConfiguration("use_gazebo_rotor_feedback")),
            output="screen",
        ),
        Node(
            package="mpc_controller",
            executable="reference_generator_node",
            name="reference_generator_node",
            parameters=all_configs,
            output="screen",
        ),
        Node(
            package="mpc_controller",
            executable="mpc_controller_node",
            name="mpc_controller_node",
            parameters=all_configs + [{"enable_gazebo_rotor_feedback":
                                       ParameterValue(LaunchConfiguration("use_gazebo_rotor_feedback"),
                                                      value_type=bool)}],
            output="screen",
        ),
        Node(
            package="mpc_controller",
            executable="px4_attitude_mode_node",
            name="px4_attitude_mode_node",
            parameters=all_configs,
            output="screen",
        ),
        Node(
            package="mpc_controller",
            executable="pid_mode_node",
            name="pid_mode_node",
            parameters=all_configs,
            output="screen",
        ),
    ])
