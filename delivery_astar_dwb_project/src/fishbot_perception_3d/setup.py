from setuptools import setup
from glob import glob
import os

package_name = 'fishbot_perception_3d'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='wsd',
    maintainer_email='example@example.com',
    description='3D LiDAR point cloud filtering and traversability grid nodes.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pointcloud_filter_node = fishbot_perception_3d.pointcloud_filter_node:main',
            'traversability_grid_node = fishbot_perception_3d.traversability_grid_node:main',
        ],
    },
)
