from setuptools import find_packages, setup

package_name = 'robot_adapter_mico'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shevi',
    maintainer_email='shevi@todo.todo',
    description='Robot adapter: VOSA commands to Kinova Mico via rp_pro bridge',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'mico_command = robot_adapter_mico.mico_command_node:main',
            'gripper_controller = robot_adapter_mico.gripper_controller:main',
        ],
    },
)
