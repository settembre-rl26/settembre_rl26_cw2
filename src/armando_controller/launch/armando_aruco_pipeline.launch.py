from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution

from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():

    # Parameters
    marker_size = 0.10
    reference_frame = 'base_link'
    camera_frame = 'camera_optical_frame'
    image_topic = '/camera/image_raw'
    camera_info_topic = '/camera/camera_info'
    use_sim_time = True

    target_id = LaunchConfiguration('target_id')
    marker_offset = LaunchConfiguration('marker_offset')

    # Launch arguments
    target_id_arg = DeclareLaunchArgument(
        'target_id',
        default_value='28',
        description='ID of the target ArUco marker'
    )

    marker_offset_arg = DeclareLaunchArgument(
        'marker_offset',
        default_value='0.10',
        description='Target offset along marker Z-axis [m]'
    )

    # ArUco detector
    aruco_marker_publisher_node = Node(
        package='aruco_ros',
        executable='marker_publisher',
        name='aruco_marker_publisher',
        output='screen',
        parameters=[{
            'marker_size': marker_size,
            'reference_frame': reference_frame,
            'camera_frame': camera_frame,
            'image_is_rectified': True,
            'use_sim_time': use_sim_time,
        }],
        remappings=[
            ('/image', image_topic),
            ('/camera_info', camera_info_topic),
        ]
    )

    # ArUco adapter
    aruco_adapter_node = Node(
        package='armando_controller',
        executable='aruco_adapter_node',
        name='aruco_adapter_node',
        output='screen',
        parameters=[{
            'target_id': ParameterValue(
                target_id,
                value_type=int
            ),
            'marker_offset': ParameterValue(
                marker_offset,
                value_type=float
            ),
            'use_sim_time': use_sim_time,
        }]
    )

    # KDL IK solver
    kdl_solver_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('armando_controller'),
                'launch',
                'armando_ik_kdl.launch.py'
            ])
        ),
        launch_arguments={
            'target_pose_topic': '/target_pose',
            'use_sim_time': 'true'
        }.items()
    )

    return LaunchDescription([
        target_id_arg,
        marker_offset_arg,
        aruco_marker_publisher_node,
        aruco_adapter_node,
        kdl_solver_launch
    ])