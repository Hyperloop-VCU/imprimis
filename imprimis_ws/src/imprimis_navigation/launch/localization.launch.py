from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction, RegisterEventHandler, ExecuteProcess
from launch.substitutions import PathJoinSubstitution, LaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from launch.conditions import UnlessCondition, IfCondition
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PythonExpression
from launch.event_handlers import OnProcessExit

def generate_launch_description():

    # Declare and initialize arguments
    declared_arguments = []
    declared_arguments.append(
        DeclareLaunchArgument(
            "hardware_type",
            default_value="real",
            choices=("real", "simulated"),
            description="Choose between real or simulated hardware.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "show_sim",
            default_value="true",
            description="If false, runs Gazebo in headless mode (no GUI, just server). If true, runs the GUI like normal."
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "map_type",
            default_value="gps",
            choices=("lidar", "gps", "fake"),
            description="If lidar, the map frame is generated from SLAM. If gps, the map frame is generated from fusing local odom with GPS. If fake, map is identical to odom."
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_controller",
            default_value="false",
            description="Whether or not to start up the logitech controller input node.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "disable_local_ekf",
            default_value="false",
            description="If false, a local EKF node fuses wheel odom with other local odom sources. If true, wheel odom is the sole local odom source.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "world",
            default_value="igvc2027",
            description="World file used for simulation (excluding the .sdf). It must be located in imprimis_hardware_platform/worlds",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_lidar",
            default_value="true",
            description="MUST be true if map_type = lidar. If map type = gps, this can be disabled, affecting navigation but not localization."
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "ui_type",
            default_value="rviz",
            choices=("foxglove", "rviz", "none"),
            description="Use foxglove_bridge + (separate) foxglove studio, rosbridge + (separate) gps goal input + rviz, or no bridges / UIs.",
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_rtk",
            default_value="false",
            choices=("true","false"),
            description="Whether or not to use RTK when using the GPS-generated map frame"
        )
    )
    declared_arguments.append(
        DeclareLaunchArgument(
            "use_cams",
            default_value="false",
            choices=("true","false"),
            description="Whether or not to use IRL cams."
        )
    )
    hardware_type = LaunchConfiguration("hardware_type")
    use_controller = LaunchConfiguration("use_controller")
    disable_local_ekf = LaunchConfiguration("disable_local_ekf")
    world = LaunchConfiguration("world")
    map_type = LaunchConfiguration("map_type")
    show_sim = LaunchConfiguration("show_sim")
    use_lidar = LaunchConfiguration("use_lidar")
    ui_type = LaunchConfiguration("ui_type")
    use_rtk = LaunchConfiguration("use_rtk")
    use_cams = LaunchConfiguration("use_cams")

    nav_config_src_dir = PathJoinSubstitution([FindPackageShare("imprimis_navigation"), '../../../../src/imprimis_navigation/config'])


    # simulated
    imprimis_sim_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([PathJoinSubstitution([FindPackageShare('imprimis_hardware_platform'), 'launch', 'imprimis_sim.launch.py'])]),
        launch_arguments={
            'use_controller': use_controller,
            'publish_odom_tf': disable_local_ekf,
            'world': world,
            'show_sim:': show_sim,
            'use_gps': PythonExpression(["'true' if '", map_type, "' == 'gps' else 'false'"]),
            'use_lidar': use_lidar,
            'ui_type': ui_type
        }.items(),
        condition=IfCondition(PythonExpression(["'", hardware_type, "' == 'simulated'"]))
    )

    # real
    imprimis_hardware_launch = IncludeLaunchDescription(
            PythonLaunchDescriptionSource([PathJoinSubstitution([FindPackageShare('imprimis_hardware_platform'), 'launch', 'imprimis_hardware.launch.py'])]),
            launch_arguments={
                'use_controller': use_controller,
                'publish_odom_tf': disable_local_ekf,
                'use_gps': PythonExpression(["'true' if '", map_type, "' == 'gps' else 'false'"]),
                'use_lidar': use_lidar,
                'ui_type': ui_type,
                'use_rtk': use_rtk,
                'use_cams': use_cams
            }.items(),
            condition=IfCondition(PythonExpression(["'", hardware_type, "' == 'real'"]))
        )
    
    
    # Local EKF node for local odom fusion from multiple sources
    local_ekf_config = PathJoinSubstitution([ nav_config_src_dir, "Local_EKF.yaml"])
    local_ekf = Node(
        package="robot_localization",
        executable="ekf_node",
        name="ekf_local",
        parameters=[local_ekf_config, {"use_sim_time": PythonExpression(["'", hardware_type, "' == 'simulated'"])}],
        # set_pose is both a topic and a service, and robot_localization names it relative to the
        # namespace, so without this both EKFs would answer on the same /set_pose.
        remappings=[('/odometry/filtered', '/odometry/filtered/local'), ('set_pose', 'ekf_local/set_pose')],
        arguments=["--ros-args", "--log-level", "warn"],
        condition=UnlessCondition(disable_local_ekf)
    )

    
    # Helper node to wait for odom -> base_link
    wait_for_odom_tf = Node(
        package="utils",
        executable="wait_for_tf",
        parameters=[{
            "source_frame": "odom",
            "target_frame": "base_link",
        }]
    )

    # SLAM-based map frame
    slam_config = PathJoinSubstitution([nav_config_src_dir, "SLAM.yaml"])
    SLAM_scanmatcher = RegisterEventHandler(OnProcessExit(
        target_action=wait_for_odom_tf,
        on_exit=[Node(
            package='scanmatcher',
            executable='scanmatcher_node',
            parameters=[slam_config, {"use_sim_time": PythonExpression(["'", hardware_type, "' == 'simulated'"])}],
            remappings=[('/input_cloud','/velodyne_points'), ("imu", "imu/data")],
            output='screen',
            arguments=["--ros-args", "--log-level", "info"],
            condition=IfCondition(PythonExpression(["'", map_type, "' == 'lidar'"]))
        )],
    ))

    # Faked map frame
    map_faker = RegisterEventHandler(OnProcessExit(
        target_action=wait_for_odom_tf,
        on_exit=[Node(
            package="tf2_ros",
            executable="static_transform_publisher",
            arguments=["--frame-id", "map", "--child-frame-id", "odom", "--x", "0", "--y", "0", "--z", "0", "--roll", "0", "--pitch", "0", "--yaw", "0"],
            condition=IfCondition(PythonExpression(["'", map_type, "' == 'fake'"]))
        )],
    ))

    # Faked odom frame (used in early testing)
    odom_faker = TimerAction(
        period=5.0,
        actions=[
            Node(
                package="tf2_ros",
                executable="static_transform_publisher",
                arguments=["--frame-id", "odom", "--child-frame-id", "base_link", "--x", "0", "--y", "0", "--z", "0", "--roll", "0", "--pitch", "0", "--yaw", "0"],
                output='screen'
            )
        ],
    )

    # GPS-based map frame
    navsat_transform_config = PathJoinSubstitution([nav_config_src_dir, "navsat_transform.yaml"])
    global_ekf_config = PathJoinSubstitution([nav_config_src_dir, "Global_EKF.yaml"])
    # On the real robot the datum heading is the F9R's true-north heading, which the gate holds back until
    # begin_heading is called. The simulator has no UBX topics, so it keeps taking the heading from odometry.
    navsat_transform = RegisterEventHandler(OnProcessExit(
        target_action=wait_for_odom_tf,
        on_exit=[Node(
            package="robot_localization",
            executable="navsat_transform_node",
            parameters=[navsat_transform_config, {
                "use_sim_time": PythonExpression(["'", hardware_type, "' == 'simulated'"]),
                "use_odometry_yaw": PythonExpression(["'", hardware_type, "' == 'simulated'"]),
            }],
            remappings=[('odometry/filtered', 'odometry/filtered/global'), ('imu', '/gps/absolute_heading_imu')],
            condition=IfCondition(PythonExpression(["'", map_type, "' == 'gps'"]))
        )],
    ))
    gps_heading_gate = Node(
        package="imprimis_navigation",
        executable="gps_heading_gate",
        parameters=[{"start_automatically": False}],
        output='screen',
        condition=IfCondition(PythonExpression(["'", map_type, "' == 'gps' and '", hardware_type, "' == 'real'"]))
    )
    global_ekf = RegisterEventHandler(OnProcessExit(
        target_action=wait_for_odom_tf,
        on_exit=[Node(
            package="robot_localization",
            executable="ekf_node",
            name="ekf_global",
            parameters=[global_ekf_config, {"use_sim_time": PythonExpression(["'", hardware_type, "' == 'simulated'"])}],
            remappings=[('/odometry/filtered', '/odometry/filtered/global'), ('set_pose', 'ekf_global/set_pose')],
            arguments=["--ros-args", "--log-level", "warn"],
            condition=IfCondition(PythonExpression(["'", map_type, "' == 'gps'"]))
        )],
    ))
    return LaunchDescription(declared_arguments + [
        # always
        imprimis_hardware_launch,
        imprimis_sim_launch,
        #odom_faker,
        local_ekf,
        wait_for_odom_tf,

        # If map_type is lidar
        SLAM_scanmatcher,

        # If map_type is gps
        navsat_transform,
        gps_heading_gate,
        global_ekf,

        # If map_type is fake
        map_faker
    ])