from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import FrontendLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    declared_arguments = [
        DeclareLaunchArgument(
            "ur_type",
            default_value="ur5e",
            description="Type/series of used UR robot.",
        ),
        DeclareLaunchArgument(
            "rohand_mount_xyz",
            default_value="0 0 0",
            description="Translation from the arm flange frame to the hand base_link.",
        ),
        DeclareLaunchArgument(
            "rohand_mount_rpy",
            default_value="141592653589793 0 3.141592653589793",
            description="Rotation (rpy) from the arm flange frame to the hand base_link.",
        ),
        DeclareLaunchArgument(
            "rohand_tcp_xyz",
            default_value="0 0 0",
            description="Translation from the hand base_link to the TCP frame.",
        ),
        DeclareLaunchArgument(
            "rohand_tcp_rpy",
            default_value="0 0 0",
            description="Rotation (rpy) from the hand base_link to the TCP frame.",
        ),
    ]

    return LaunchDescription(
        declared_arguments
        + [
            IncludeLaunchDescription(
                FrontendLaunchDescriptionSource(
                    PathJoinSubstitution(
                        [
                            FindPackageShare("ur_description"),
                            "launch",
                            "view_ur_with_rohand.launch.xml",
                        ]
                    )
                ),
                launch_arguments={
                    "ur_type": LaunchConfiguration("ur_type"),
                    "rohand_mount_xyz": LaunchConfiguration("rohand_mount_xyz"),
                    "rohand_mount_rpy": LaunchConfiguration("rohand_mount_rpy"),
                    "rohand_tcp_xyz": LaunchConfiguration("rohand_tcp_xyz"),
                    "rohand_tcp_rpy": LaunchConfiguration("rohand_tcp_rpy"),
                }.items(),
            )
        ]
    )
