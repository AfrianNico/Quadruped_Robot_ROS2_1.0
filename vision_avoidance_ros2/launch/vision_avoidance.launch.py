from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'model_path',
            description='Path absolut ke model TANPA ekstensi, mis. /home/user/models/best'
        ),
        DeclareLaunchArgument('class_mapping_path', default_value=''),
        DeclareLaunchArgument('camera_index', default_value='0'),
        DeclareLaunchArgument('debug_view', default_value='false'),
        DeclareLaunchArgument('debug_capture_dir', default_value='captures'),
        DeclareLaunchArgument('telemetry_enabled', default_value='false'),
        DeclareLaunchArgument('command_stability_frames', default_value='5'),
        DeclareLaunchArgument('obstacle_confirmation_frames', default_value='3'),
        DeclareLaunchArgument('obstacle_hold_seconds', default_value='0.30'),
        DeclareLaunchArgument('capture_rate_hz', default_value='17.0'),
        DeclareLaunchArgument('max_inference_result_age_seconds', default_value='0.5'),
        DeclareLaunchArgument('frame_buffer_size', default_value='2'),
        DeclareLaunchArgument('portal_class_name', default_value='Portal'),
        DeclareLaunchArgument('portal_stop_area_ratio', default_value='0.12'),
        DeclareLaunchArgument('portal_verification_frames', default_value='5'),
        DeclareLaunchArgument('portal_duck_frames', default_value='10'),
        DeclareLaunchArgument('portal_verification_confidence', default_value='0.70'),

        Node(
            package='vision_avoidance_ros2',
            executable='vision_node',
            name='vision_avoidance_node',
            output='screen',
            parameters=[{
                'model_path': LaunchConfiguration('model_path'),
                'class_mapping_path': LaunchConfiguration('class_mapping_path'),
                'camera_index': LaunchConfiguration('camera_index'),
                'debug_view': LaunchConfiguration('debug_view'),
                'debug_capture_dir': LaunchConfiguration('debug_capture_dir'),
                'telemetry_enabled': LaunchConfiguration('telemetry_enabled'),
                'command_stability_frames': LaunchConfiguration('command_stability_frames'),
                'obstacle_confirmation_frames': LaunchConfiguration('obstacle_confirmation_frames'),
                'obstacle_hold_seconds': LaunchConfiguration('obstacle_hold_seconds'),
                'capture_rate_hz': LaunchConfiguration('capture_rate_hz'),
                'max_inference_result_age_seconds': LaunchConfiguration('max_inference_result_age_seconds'),
                'frame_buffer_size': LaunchConfiguration('frame_buffer_size'),
                'portal_class_name': LaunchConfiguration('portal_class_name'),
                'portal_stop_area_ratio': LaunchConfiguration('portal_stop_area_ratio'),
                'portal_verification_frames': LaunchConfiguration('portal_verification_frames'),
                'portal_duck_frames': LaunchConfiguration('portal_duck_frames'),
                'portal_verification_confidence': LaunchConfiguration('portal_verification_confidence'),
            }],
        ),
    ])
