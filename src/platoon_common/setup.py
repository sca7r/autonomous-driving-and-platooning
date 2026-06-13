from setuptools import setup

package_name = 'platoon_common'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='harsh patil',
    maintainer_email='harsh.patil@example.com',
    description='Shared utilities for the Platoon stack: QoS profiles, heartbeat, lifecycle helpers.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={'console_scripts': []},
)
