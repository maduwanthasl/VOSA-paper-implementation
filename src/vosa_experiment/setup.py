from setuptools import find_packages, setup

package_name = 'vosa_experiment'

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
    description='Experiment logging and user study management for VOSA',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'experiment_logger = vosa_experiment.experiment_logger_node:main',
            'trial_manager = vosa_experiment.trial_manager:main',
        ],
    },
)
