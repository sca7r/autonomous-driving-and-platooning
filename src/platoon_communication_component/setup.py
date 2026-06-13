from setuptools import setup

package_name = 'platoon_communication_component'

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
    license='TODO: License declaration',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'communication_node = platoon_communication_component.platoon_communication_component:main' ,
            'sub_node = platoon_communication_component.sub_node:main',
            'User_Inputs = platoon_communication_component.platoon_user_interface_input:main',
            'Lead_Vehicle = platoon_communication_component.platoon_lead_vehicle:main',
        ],
    },
)
