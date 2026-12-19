"""U2SC132 原生 USB 双目和可选 IMU；旧 V4L2 入口保持原默认值."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    """量程系数必须由厂家确认，默认只发布图像和原始 metadata."""
    options = {
        'status_log_interval_sec': ('5.0', float),
        'require_camera_calibration': ('false', bool),
        'usb_serial': ('', str),
        'usb_transfer_count': ('16', int),
        'usb_queue_capacity': ('256', int),
        'usb_stop_on_error': ('false', bool),
        'usb_clock_sync': ('false', bool),
        'usb_require_usb3': ('false', bool),
        'usb_trace_lifecycle': ('false', bool),
        'usb_startup_timeout_ms': ('3000', int),
        'usb_idle_timeout_ms': ('3000', int),
        'usb_shutdown_timeout_ms': ('3000', int),
        'pixel_format': ('MJPEG', str),
        'framerate': ('30', int),
        'publish_framerate': ('0', int),
        'publish_left_color': ('false', bool),
        'left_color_framerate': ('15', int),
        'swap_left_right': ('false', bool),
        'rotate_180': ('false', bool),
        'independent_images': ('false', bool),
        'enable_imu': ('false', bool),
        'gyro_lsb_per_deg_s': ('0.0', float),
        'accel_lsb_per_g': ('0.0', float),
        'imu_frame_id': ('camera_imu_frame', str),
        'left_frame_id': ('cam0', str),
        'right_frame_id': ('cam1', str),
        'left_camera_info_file': ('', str),
        'right_camera_info_file': ('', str),
        'camera_time_offset_ms': ('0.0', float),
        'stop_on_imu_gap': ('true', bool),
        'require_valid_exposure': ('true', bool),
        'max_imu_gap_ms': ('20.0', float),
        'max_imu_frame_offset_ms': ('100.0', float),
        'reconnect_delay_ms': ('1000', int),
        'qos_depth': ('4', int),
        'reliable_qos': ('false', bool),
        'image_qos_depth': ('0', int),
        'imu_qos_depth': ('0', int),
        'imu_reliable_qos': (LaunchConfiguration('reliable_qos'), bool),
        'publish_vendor_metadata': ('true', bool),
        'skip_unsubscribed_images': ('false', bool),
        'image_width': ('2560', int),
        'image_height': ('960', int),
    }
    topic_defaults = {
        'left_image_topic': '/cam0/image_raw',
        'right_image_topic': '/cam1/image_raw',
        'left_color_image_topic': '/cam0/image_color',
        'left_info_topic': '/cam0/camera_info',
        'right_info_topic': '/cam1/camera_info',
        'imu_topic': '/camera/imu/data_raw',
        'metadata_topic': '/camera/vendor_metadata',
        'diagnostics_topic': '/camera/diagnostics',
    }
    arguments = [DeclareLaunchArgument(name, default_value=default)
                 for name, (default, _) in options.items()]
    arguments += [DeclareLaunchArgument(name, default_value=default)
                  for name, default in topic_defaults.items()]
    arguments += [
        DeclareLaunchArgument('use_composition', default_value='false'),
        DeclareLaunchArgument('use_intra_process_comms', default_value='false'),
        DeclareLaunchArgument('container_name', default_value='u2sc132_camera_container'),
        # These are launch process budgets, not camera parameters. Preserve
        # Humble defaults; a diagnostic entry can allow slower USB cleanup.
        DeclareLaunchArgument('sigterm_timeout', default_value='5.0'),
        DeclareLaunchArgument('sigkill_timeout', default_value='5.0'),
    ]
    parameters = {name: ParameterValue(LaunchConfiguration(name), value_type=value_type)
                  for name, (_, value_type) in options.items()}
    parameters.update({
        'capture_backend': 'u2sc132_usb',
        'apply_camera_controls': False,
        'software_auto_exposure': False,
        'use_sim_time': False,
    })
    sources = ['/cam0/image_raw', '/cam1/image_raw', '/cam0/image_color', '/cam0/camera_info',
               '/cam1/camera_info', '~/imu', '~/vendor_metadata', '~/diagnostics']
    remappings = [(source, LaunchConfiguration(name))
                  for source, name in zip(sources, topic_defaults)]
    return LaunchDescription(arguments + [Node(
        package='stereo_v4l2_camera', executable='stereo_v4l2_direct_node',
        name='u2sc132_camera_imu_node', output='screen',
        sigterm_timeout=LaunchConfiguration('sigterm_timeout'),
        sigkill_timeout=LaunchConfiguration('sigkill_timeout'),
        condition=UnlessCondition(LaunchConfiguration('use_composition')),
        parameters=[parameters], remappings=remappings,
    ), ComposableNodeContainer(
        name=LaunchConfiguration('container_name'), namespace='',
        package='rclcpp_components', executable='component_container', output='screen',
        sigterm_timeout=LaunchConfiguration('sigterm_timeout'),
        sigkill_timeout=LaunchConfiguration('sigkill_timeout'),
        condition=IfCondition(LaunchConfiguration('use_composition')),
        composable_node_descriptions=[ComposableNode(
            package='stereo_v4l2_camera',
            plugin='stereo_v4l2_camera::StereoV4l2DirectNode',
            name='u2sc132_camera_imu_node', parameters=[parameters], remappings=remappings,
            extra_arguments=[{'use_intra_process_comms': ParameterValue(
                LaunchConfiguration('use_intra_process_comms'), value_type=bool)}],
        )],
    )])
