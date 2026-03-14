from setuptools import find_packages, setup

package_name = 'vosa_intent'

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
    description='VOSA intent estimation: confidence scoring and goal inference',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'intent_estimator = vosa_intent.intent_estimator_node:main',
        ],
    },
)
