"""Build the ROS 2 Python package and install launch files and map data."""

from glob import glob

from setuptools import find_packages, setup

package_name = 'my_robot'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', sorted(glob('launch/*.launch.py'))),
        ('share/' + package_name + '/maps', [
            'maps/my_map.yaml', 'maps/my_map_trinary.yaml', 'maps/my_map.pgm',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='MTMT0111',
    maintainer_email='251406356+MTMT0111@users.noreply.github.com',
    description='TurtleBot3 simulation, laser-based motion control and frontier detection.',
    license='Unspecified',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'hello_ros = my_robot.hello_ros:main',
            'move_robot = my_robot.move_robot:main',
            'avoid_obstacle = my_robot.avoid_obstacle:main',
            'exploration_node = my_robot.exploration_node:main',
        ],
    },
)
