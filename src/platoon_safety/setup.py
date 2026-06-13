import os
from glob import glob
from setuptools import setup

package_name = 'platoon_safety'

setup(
    name=package_name,
    version='0.1.0',
    packages=[package_name],
    data_files=[
        ('share/ament_index/resource_index/packages',
         ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='harsh patil',
    maintainer_email='harsh.patil@example.com',
    description='Cross-cutting safety layer: supervisor, command arbiter, diagnostics.',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'safety_supervisor = platoon_safety.safety_supervisor:main',
            'command_arbiter = platoon_safety.command_arbiter:main',
            'diagnostics_aggregator = platoon_safety.diagnostics_aggregator:main',
        ],
    },
)
