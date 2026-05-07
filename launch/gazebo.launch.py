import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, AppendEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
import xacro

def generate_launch_description():
    pkg_name = 'mi_rover_description'
    pkg_share = get_package_share_directory(pkg_name)

    set_env_vars_resources = AppendEnvironmentVariable(
        'GZ_SIM_RESOURCE_PATH',
        os.path.join(pkg_share, '..')
    )

    xacro_file = os.path.join(pkg_share, 'urdf', 'rover_completo.urdf.xacro')
    robot_description_config = xacro.process_file(xacro_file)
    robot_description = {'robot_description': robot_description_config.toxml()}

    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[robot_description]
    )

    world_sdf = os.path.join(pkg_share, 'worlds', 'simulation.sdf')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')]),
        launch_arguments={'gz_args': world_sdf + ' -r'}.items()
    )

    spawn_entity = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-topic', 'robot_description', '-name', 'mi_rover', '-z', '0.5'],
        output='screen'
    )

    # Cargar y activar controladores
    load_joint_state_broadcaster = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['joint_state_broadcaster', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    load_brazo_controller = Node(
        package='controller_manager',
        executable='spawner',
        arguments=['brazo_controller', '--controller-manager', '/controller_manager'],
        output='screen'
    )

    # Bridge Ignition camera topics to the ZED2i topic names zed_aruco_node expects
    camera_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            '/world/empty/model/mi_rover/link/Chasis/sensor/camera_sensor/image'
            '@sensor_msgs/msg/Image[ignition.msgs.Image',
            '/world/empty/model/mi_rover/link/Chasis/sensor/camera_sensor/camera_info'
            '@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo',
        ],
        remappings=[
            ('/world/empty/model/mi_rover/link/Chasis/sensor/camera_sensor/image',
             '/zed2i/zed_node/rgb/color/rect/image'),
            ('/world/empty/model/mi_rover/link/Chasis/sensor/camera_sensor/camera_info',
             '/zed2i/zed_node/rgb/color/rect/camera_info'),
        ],
        output='screen',
    )

    return LaunchDescription([
        set_env_vars_resources,
        node_robot_state_publisher,
        gazebo,
        spawn_entity,
        load_joint_state_broadcaster,
        load_brazo_controller,
        camera_bridge,
    ])
