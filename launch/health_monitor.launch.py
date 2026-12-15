from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory("tb4_health_monitor")
    monitor_params = PathJoinSubstitution([pkg_share, "config", "monitor_params.yaml"])
    aggregator_params = PathJoinSubstitution([pkg_share, "config", "aggregator.yaml"])

    use_sim_time = LaunchConfiguration("use_sim_time")
    scan_topic = LaunchConfiguration("scan_topic")
    odom_topic = LaunchConfiguration("odom_topic")

    return LaunchDescription([
        DeclareLaunchArgument(
            "use_sim_time",
            default_value="true",
            choices=["true", "false"],
            description="Use /clock simulation time",
        ),
        DeclareLaunchArgument(
            "scan_topic",
            default_value="/scan",
            description="LaserScan topic to monitor (override for fault injection)",
        ),
        DeclareLaunchArgument(
            "odom_topic",
            default_value="/odom",
            description="Odometry topic to monitor (override for fault injection)",
        ),
        Node(
            package="tb4_health_monitor",
            executable="tb4_health_node",
            name="tb4_health_node",
            output="screen",
            parameters=[
                monitor_params,
                {
                    "use_sim_time": use_sim_time,
                    "scan.topic": scan_topic,
                    "odom.topic": odom_topic,
                },
            ],
        ),
        Node(
            package="diagnostic_aggregator",
            executable="aggregator_node",
            output="screen",
            parameters=[aggregator_params, {"use_sim_time": use_sim_time}],
        ),
    ])
