"""
Swarm Kamikaze Launch File
==========================
Starts the full simulation stack:
  1. Gazebo Harmonic (gz sim)  — 3-D physics + rendering
  2. ros_gz_bridge             — bidirectional ROS 2 ↔ Gazebo topic bridge
  3. swarm_controller          — FSM + Boids + Physics swarm node
  4. telemetry_logger          — CSV logger + live mission status

Tunable parameters (pass via ros2 launch ... key:=value):
  world_file       path to .world SDF (default: kamikaze_target.world)
  cruise_speed     [m/s]   default 14.0
  terminal_speed   [m/s]   default 30.0
  formation_alt    [m]     default 15.0
  wind_speed       [m/s]   default 2.5
  enable_boids     true/false
  enable_drag      true/false
  enable_wind      true/false
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    # ── Declare tunable arguments ─────────────────────────────────────────────
    world_arg = DeclareLaunchArgument(
        'world_file',
        default_value='/home/pranjal/drone_swarm_project/worlds/kamikaze_target.world',
        description='Absolute path to the Gazebo SDF world file')

    cruise_arg = DeclareLaunchArgument(
        'cruise_speed', default_value='14.0',
        description='Drone cruise speed [m/s]')

    terminal_arg = DeclareLaunchArgument(
        'terminal_speed', default_value='30.0',
        description='Drone terminal-attack speed [m/s]')

    form_alt_arg = DeclareLaunchArgument(
        'formation_alt', default_value='15.0',
        description='Formation staging altitude [m]')

    wind_arg = DeclareLaunchArgument(
        'wind_speed', default_value='2.5',
        description='Constant wind speed [m/s]')

    boids_arg = DeclareLaunchArgument(
        'enable_boids', default_value='true',
        description='Enable Boids flocking algorithm')

    drag_arg = DeclareLaunchArgument(
        'enable_drag', default_value='true',
        description='Enable aerodynamic drag model')

    wind_en_arg = DeclareLaunchArgument(
        'enable_wind', default_value='true',
        description='Enable wind disturbance model')

    # ── 1. Gazebo simulator ───────────────────────────────────────────────────
    gazebo = ExecuteProcess(
        cmd=['gz', 'sim', '-v', '4', '-r',
             LaunchConfiguration('world_file')],
        output='screen',
        additional_env={
            'GZ_SIM_RESOURCE_PATH':
                '/home/pranjal/drone_swarm_project/worlds/models:/home/pranjal/PX4-Autopilot/Tools/simulation/gz/models'
        }
    )

    # ── 2. ROS ↔ Gazebo bridge ────────────────────────────────────────────────
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_ros_bridge',
        arguments=[
            # Drone odometry: Gazebo → ROS
            '/model/drone0/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/drone1/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/drone2/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/drone3/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/drone4/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/model/drone5/odometry@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            # Velocity commands: ROS → Gazebo
            '/model/drone0/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/model/drone1/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/model/drone2/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/model/drone3/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/model/drone4/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/model/drone5/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
        ],
        output='screen'
    )

    # ── 3. Swarm controller node ──────────────────────────────────────────────
    # Parameters are passed as strings; the node uses declare_parameter with
    # typed defaults so ROS 2 will coerce them correctly at runtime.
    swarm_node = Node(
        package='swarm_kamikaze',
        executable='swarm_node',
        name='swarm_controller',
        output='screen',
        parameters=[{
            'cruise_speed':       LaunchConfiguration('cruise_speed'),
            'terminal_speed':     LaunchConfiguration('terminal_speed'),
            'formation_altitude': LaunchConfiguration('formation_alt'),
            'wind_speed':         LaunchConfiguration('wind_speed'),
            'enable_boids':       LaunchConfiguration('enable_boids'),
            'enable_drag':        LaunchConfiguration('enable_drag'),
            'enable_wind':        LaunchConfiguration('enable_wind'),
        }]
    )

    # ── 4. Telemetry logger node ──────────────────────────────────────────────
    telem_node = Node(
        package='swarm_kamikaze',
        executable='telemetry_node',
        name='telemetry_logger',
        output='screen',
    )

    return LaunchDescription([
        # Arguments
        world_arg, cruise_arg, terminal_arg, form_alt_arg,
        wind_arg, boids_arg, drag_arg, wind_en_arg,
        # Processes
        gazebo, bridge, swarm_node, telem_node,
    ])