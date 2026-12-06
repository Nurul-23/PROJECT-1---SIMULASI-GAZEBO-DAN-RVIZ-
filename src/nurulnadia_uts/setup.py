import os
from glob import glob
from setuptools import setup

package_name = 'nurulnadia_uts'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    entry_points={'console_scripts': [
        'route_follower = nurulnadia_uts.route_follower:main',
        'arena_markers = nurulnadia_uts.arena_markers:main',
        'gen_world = nurulnadia_uts.gen_world:main',
        'detector = nurulnadia_uts.detector_node:main',
        'planner = nurulnadia_uts.planner_node:main',
        'monitor = nurulnadia_uts.monitor:main',
        'hsv_probe = nurulnadia_uts.hsv_probe:main',
        'box_photographer = nurulnadia_uts.box_photographer:main',
    ]},
)
