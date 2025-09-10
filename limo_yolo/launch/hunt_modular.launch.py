from launch import LaunchDescription
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('limo_yolo')
    mux_cfg = os.path.join(pkg_share, 'config', 'twist_mux.yaml')

    return LaunchDescription([
        Node(package='limo_yolo', executable='yolo_node', name='detector',
             parameters=[{'image_topic': '/limo/depth_camera_link/image_raw',
                          'model': 'yolov8n.pt', 'score_thresh': 0.35,
                          'filter_class': 'dog', 'publish_annotated': True}]),
        Node(package='limo_yolo', executable='localizer', name='localizer',
             parameters=[{'target_class': 'dog'}]),
        Node(package='limo_yolo', executable='tracker', name='tracker',
             parameters=[{
                 'in_topic': '/target_3d',
                 'out_topic': '/target_3d_tracked',
                 'alpha': 0.4,
                 'max_gap_sec': 0.8,
                 'publish_rate_hz': 20.0,
                 'marker_scale': 0.12,
             }]),
        Node(package='limo_yolo', executable='discoverer', name='discoverer',
             # Discoverer listens to tracked topic now
             parameters=[{'timeout_no_target': 0.8}],
             remappings=[('/target_3d', '/target_3d_tracked')]),
        Node(package='limo_yolo', executable='booper', name='booper',
             # Booper follows the tracked point
             remappings=[('/target_3d', '/target_3d_tracked')]),

        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            parameters=[mux_cfg],  # <-- load as params file
            remappings=[('/cmd_vel_out', '/cmd_vel')],  # <-- send to the robot
            output='screen',
        ),

        Node(package='limo_yolo', executable='state_manager', name='state_manager'),
    ])
