from setuptools import setup

package_name = 'platoon_lateral_controller'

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
    description='TODO: Package description',
    license='Apache 2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        'platoon_lateral_controller = platoon_lateral_controller.platoon_lateral_controller:main',
        ],
    },
)
