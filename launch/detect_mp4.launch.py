from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    video_path_arg = DeclareLaunchArgument(
        'video_path',
        default_value='',
        description='Path to the MP4 video file'
    )

    detector_arg = DeclareLaunchArgument(
        'detector',
        default_value='dummy',
        description='Detector type: dummy or dnn'
    )

    model_path_arg = DeclareLaunchArgument(
        'model_path',
        default_value='',
        description='Path to ONNX model (for dnn mode)'
    )

    detector_tracker_node = Node(
        package='rm_vehicle_perception',
        executable='detector_tracker_node',
        name='detector_tracker_node',
        parameters=[{
            'video_path': LaunchConfiguration('video_path'),
            'detector': LaunchConfiguration('detector'),
            'model_path': LaunchConfiguration('model_path')
        }],
        output='screen'
    )

    image_view_node = Node(
        package='image_view',
        executable='image_view',
        name='debug_viewer',
        remappings=[('image', '/detector_tracker_node/debug/image')],
        output='screen'
    )

    return LaunchDescription([
        video_path_arg,
        detector_arg,
        model_path_arg,
        detector_tracker_node,
        image_view_node
    ])
