from glob import glob
import os
from setuptools import find_packages, setup

package_name = 'leverforce_ros2'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*.urdf')),
        (os.path.join('share', package_name, 'meshes'), glob('meshes/*.stl')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Juan F. Olaya-Figueroa',
    maintainer_email='juanfelipe.olayafigueroa@bht-berlin.de',
    description='ROS 2 wrapper, haptic renderer, URDF visualization, and actuator driver for LeverForce.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'vr_input_node = leverforce_ros2.vr_input_node:main',
            'haptic_renderer_node = leverforce_ros2.haptic_renderer_node:main',
            'actuator_driver_node = leverforce_ros2.actuator_driver_node:main',
            'haptic_gui_node = leverforce_ros2.haptic_gui_node:main',
        ],
    },
)
