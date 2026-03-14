from setuptools import find_packages, setup

package_name = 'vosa_perception'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='shevi',
    maintainer_email='shevi@todo.todo',
    description='VOSA perception: object candidate extraction from rp_pro pipeline outputs',
    license='MIT',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'candidate_extractor = vosa_perception.candidate_extractor_node:main',
        ],
    },
)
