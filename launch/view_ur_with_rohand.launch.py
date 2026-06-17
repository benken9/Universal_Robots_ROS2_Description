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
            description="Translation from the arm wrist_3_link to the hand base_link.",
        ),
        DeclareLaunchArgument(
            "rohand_mount_rpy",
            default_value="0 1.5707963267948966 0",
            description="Rotation (rpy) from the arm wrist_3_link to the hand base_link.",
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
                }.items(),
            )
        ]
    )
