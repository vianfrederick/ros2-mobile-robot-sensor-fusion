from setuptools import find_packages, setup

package_name = 'robot_controller'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='Vian Frederick',
    maintainer_email='vianfrederick@gmail.com',
    description='Closed-loop control and recording nodes for a TurtleBot3 in Gazebo: go-to-point P-controller with saturation and acceleration limits, and a run recorder for analysis.',
    license='MIT',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'circle_driver = robot_controller.circle_driver:main',
            'drive_distance = robot_controller.drive_distance:main',
            'heading_monitor = robot_controller.heading_monitor:main',
            'go_to_point = robot_controller.go_to_point:main',
            'run_recorder = robot_controller.run_recorder:main'
        ],
    },
)
