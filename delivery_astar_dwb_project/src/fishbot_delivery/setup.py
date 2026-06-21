from setuptools import setup
from glob import glob
import os

package_name = 'fishbot_delivery'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools', 'PyYAML'],
    zip_safe=True,
    maintainer='delivery_robot',
    maintainer_email='712217ping@gmail.com',
    description='Multi-point express delivery task package for FishBot simulation.',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'delivery_manager = fishbot_delivery.delivery_manager:main',
            'initial_pose_publisher = fishbot_delivery.initial_pose_publisher:main',
            'pickup_console = fishbot_delivery.pickup_console:main',
            'notice_printer = fishbot_delivery.notice_printer:main',
            'dynamic_obstacle_manager = fishbot_delivery.dynamic_obstacle_manager:main',
            'collision_guard = fishbot_delivery.collision_guard:main',
            'sim_localization_guard = fishbot_delivery.sim_localization_guard:main',
            'costmap_fast_clearer = fishbot_delivery.costmap_fast_clearer:main',
            'large_scene_generator = fishbot_delivery.large_scene_generator:main',
        ],
    },
)
