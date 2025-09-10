from setuptools import setup

package_name = 'limo_yolo'

setup(
    name=package_name,
    version='0.0.1',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', ['launch/detect_launch.py', 'launch/hunt_modular.launch.py']),
        ('share/' + package_name + '/config', ['config/twist_mux.yaml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='you',
    maintainer_email='you@example.com',
    description='YOLOv8 detector publishing vision_msgs on LIMO',
    license='Apache-2.0',
    entry_points={
       'console_scripts': [
        'yolo_node = limo_yolo.detector:main',
        'localizer = limo_yolo.localizer:main',
        'discoverer = limo_yolo.discoverer:main',
        'booper = limo_yolo.booper:main',
        'tracker = limo_yolo.tracker:main',
        'state_manager = limo_yolo.state_manager:main',
        ],
    },
)
