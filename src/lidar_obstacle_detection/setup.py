from setuptools import setup

package_name = 'lidar_obstacle_detector'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        # Add any additional resources like launch files, config, etc. if necessary
    ],
    install_requires=[
        'setuptools',
        'rclpy',            # ROS 2 Python client library
        'sensor_msgs',      # ROS 2 message type for sensor data
        'std_msgs',         # Standard message types like Bool
    ],
    zip_safe=True,
    maintainer='harsh patil',
    maintainer_email='harsh.patil@example.com',
    description='LiDAR-based obstacle detection for ROS 2',
    license='Apache License 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'lidar_obstacle_detector = lidar_obstacle_detector.main:main',  # Corrected to 'main'
        ],
    },
)

