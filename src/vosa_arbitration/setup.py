from setuptools import find_packages, setup

package_name = 'vosa_arbitration'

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
    description='VOSA arbitration: blended control and task state machine',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'arbitration = vosa_arbitration.arbitration_node:main',
            'task_state_machine = vosa_arbitration.task_state_machine:main',
        ],
    },
)
