import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory('moon_star')
    gazebo_ros = get_package_share_directory('gazebo_ros')

    world = os.path.join(pkg, 'worlds', 'ship_deck.world')
    robot = os.path.join(pkg, 'models', 'deck_robot', 'model.sdf')

    auto = LaunchConfiguration('auto')
    auto_arg = DeclareLaunchArgument(
        'auto', default_value='true',
        description='true: hilal ve yildiz servis cagirmadan kendiliginden calisir')
    auto_param = ParameterValue(auto, value_type=bool)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_ros, 'launch', 'gazebo.launch.py')),
        launch_arguments={'world': world}.items())

    spawn_robot = Node(
        package='gazebo_ros', executable='spawn_entity.py',
        arguments=['-entity', 'deck_robot', '-file', robot,
                   '-x', '0', '-y', '0', '-z', '0.12'],
        output='screen')

    star = Node(package='moon_star', executable='star_node',
                parameters=[{'auto': auto_param}], output='screen')
    crescent = Node(package='moon_star', executable='crescent_node',
                    parameters=[{'auto': auto_param}], output='screen')

    return LaunchDescription([auto_arg, gazebo, spawn_robot, star, crescent])
