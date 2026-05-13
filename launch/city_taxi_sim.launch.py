from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    rviz_cfg = PathJoinSubstitution(
        [FindPackageShare('city_taxi_sim'), 'rviz', 'city_taxi_sim.rviz']
    )

    return LaunchDescription([
        Node(
            package='city_taxi_sim',
            executable='city_world_node',
            name='city_world_node',
            output='screen',
        ),
        Node(
            package='city_taxi_sim',
            executable='taxi_node',
            name='taxi_node',
            output='screen',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            name='rviz2',
            output='screen',
            arguments=['-d', rviz_cfg],
        ),
    ])
