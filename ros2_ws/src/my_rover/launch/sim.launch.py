import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_path = get_package_share_directory('my_rover')

    # Argomento per scegliere tra Wokwi e ESP32 reale (default: Wokwi)
    wokwi_url_arg = DeclareLaunchArgument(
        'wokwi_url',
        default_value='rfc2217://localhost:4000',
        description='URL di Wokwi o porta seriale fisica (es. /dev/ttyUSB0)'
    )

    # Elabora il file Xacro dell'URDF 
    robot_description = xacro.process_file(
        os.path.join(pkg_path, 'urdf', 'rover.urdf.xacro')
    ).toxml()

    # Percorso del mondo con gli ostacoli
    world_path = os.path.join(pkg_path, 'worlds', 'arena.sdf')

    # Avvia Gazebo Sim con il mondo personalizzato
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': f'-r {world_path}'}.items()
    )

    # Pubblica le trasformazioni TF del robot
    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
        output='screen'
    )

    # Inserisce il rover nella simulazione
    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'my_rover', '-z', '0.1'],
        output='screen'
    )

    # Ponte bidirezionale ROS 2 <-> Gazebo per comandi
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/us_front/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/us_left/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/us_right/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
        ],
        output='screen'
    )

    # Nodo C++ con l'algoritmo di Braitenberg
    # Il remapping devia l'uscita su /cmd_vel_auto per farla arbitrare da wokwi_bridge
    controller = Node(
        package='my_rover',
        executable='rover_controller',
        parameters=[{'use_sim_time': True}],
        remappings=[('/cmd_vel', '/cmd_vel_auto')],
        output='screen'
    )

    # Bridge verso Wokwi o ESP32 reale (arbitro manuale/automatico + invio seriale/UDP)
    wokwi_bridge = Node(
        package='my_rover',
        executable='wokwi_bridge.py',
        name='wokwi_bridge',
        parameters=[{'wokwi_url': LaunchConfiguration('wokwi_url')}],
        output='screen'
    )

    return LaunchDescription([
        wokwi_url_arg,
        gz_sim,
        rsp,
        spawn,
        bridge,
        controller,
        wokwi_bridge
    ])
