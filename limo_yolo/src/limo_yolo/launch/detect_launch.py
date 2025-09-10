from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='limo_yolo',
            executable='yolo_node',
            name='limo_yolo',
            output='screen',
            parameters=[{
                'image_topic': '/limo/depth_camera_link/image_raw',
                'model': 'yolov8n.pt',
                'score_thresh': 0.35,
                'filter_class': '',          # set to 'dog' to only emit dogs
                'publish_annotated': True,
            }],
        ),
    ])
