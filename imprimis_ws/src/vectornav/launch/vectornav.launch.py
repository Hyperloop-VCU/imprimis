import os

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():

    this_dir = get_package_share_directory('vectornav')

    # Startup sequence, run before any topics are published
    declared_arguments = [
        DeclareLaunchArgument(
            'calibrate_bias',
            default_value='false',
            choices=('true', 'false'),
            description='Hold still while the filter estimates gyro bias, and check it converged, before publishing. Robot must be still.'),
        DeclareLaunchArgument(
            'set_zero',
            default_value='false',
            choices=('true', 'false'),
            description='Zero the heading (tare) before publishing. Robot must be still.'),
    ]
    calibrate_bias = LaunchConfiguration('calibrate_bias')
    set_zero = LaunchConfiguration('set_zero')

    # Vectornav
    start_vectornav_cmd = Node(
        package='vectornav',
        executable='vectornav',
        output='screen',
        parameters=[
            os.path.join(this_dir, 'config', 'vectornav.yaml'),
            {'calibrate_bias': calibrate_bias, 'set_zero': set_zero}])

    start_vectornav_sensor_msgs_cmd = Node(
        package='vectornav',
        executable='vn_sensor_msgs',
        output='screen',
        parameters=[os.path.join(this_dir, 'config', 'vectornav.yaml')],
        remappings=[
            ('vectornav/imu', 'imu/data')
        ])

    # Create the launch description and populate
    ld = LaunchDescription(declared_arguments)

    ld.add_action(start_vectornav_cmd)
    ld.add_action(start_vectornav_sensor_msgs_cmd)

    return ld
