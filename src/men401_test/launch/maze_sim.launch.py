from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    turtlebot3_gazebo_dir = FindPackageShare("turtlebot3_gazebo")
    men401_test_dir = FindPackageShare("men401_test")

    world_file = PathJoinSubstitution(
        [men401_test_dir, "worlds", "maze_world.world"]
    )

    return LaunchDescription([
        SetEnvironmentVariable(name="TURTLEBOT3_MODEL", value="burger"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [turtlebot3_gazebo_dir, "launch", "robot_state_publisher.launch.py"]
                )
            )
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [turtlebot3_gazebo_dir, "launch", "spawn_turtlebot3.launch.py"]
                )
            ),
            launch_arguments={"x_pose": "0.0", "y_pose": "0.0"}.items(),
        ),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                PathJoinSubstitution(
                    [FindPackageShare("gazebo_ros"), "launch", "gazebo.launch.py"]
                )
            ),
            launch_arguments={"world": world_file}.items(),
        ),
    ])
