from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def generate_launch_description():
    config = LaunchConfiguration("config")
    use_audio_manager = LaunchConfiguration("use_audio_manager")

    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("minicpm_realtime"), "config", "minicpm_realtime.yaml"]
                ),
                description="Path to the node parameter YAML file",
            ),
            DeclareLaunchArgument(
                "use_audio_manager",
                default_value="true",
                description="Start the bundled ALSA capture/playback node",
            ),
            Node(
                package="minicpm_realtime",
                executable="audio_manager_node",
                name="audio_manager_node",
                output="screen",
                parameters=[config],
                condition=IfCondition(use_audio_manager),
            ),
            Node(
                package="minicpm_realtime",
                executable="minicpm_realtime_node",
                name="minicpm_realtime_node",
                output="screen",
                parameters=[config],
            ),
        ]
    )
