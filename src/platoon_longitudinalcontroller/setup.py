from setuptools import setup

package_name = 'platoon_longitudinal_controller'

setup(
    name=package_name,
    version='0.0.0',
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
    description='Longitudinal controller publisher node',
    license='Apache 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'longitudinal_pubsub_node = platoon_longitudinal_controller.longitudinal_pubsub_node:main',
            "lc_pid_node = platoon_pid_lc.lc_pid_node:main"
        ],
    },
)
