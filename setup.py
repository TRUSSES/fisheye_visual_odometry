import os
from glob import glob

from setuptools import find_packages, setup


package_name = 'fisheye_visual_odometry'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml', 'README.md']),
        (os.path.join('share', package_name, 'config'),
         glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'),
         glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Akshay',
    maintainer_email='paks@seas.upenn.edu',
    description='CSI fisheye camera bring-up and visual odometry scaffolding',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'csi_gb10_camera = fisheye_visual_odometry.csi_gb10_camera_node:main',
        ],
    },
)
