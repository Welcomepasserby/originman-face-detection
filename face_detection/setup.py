from glob import glob
import os

from setuptools import find_packages, setup


package_name = 'face_detection'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='OriginMan Developer',
    maintainer_email='originman@example.com',
    description='OriginMan face perception and robot tracking control package.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'face_perception_node = face_detection.face_perception_node:main',
            'robot_control_node = face_detection.robot_control_node:main',
        ],
    },
)
