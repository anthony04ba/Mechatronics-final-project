from setuptools import find_packages, setup
from glob import glob
import os

package_name = 'men401_test'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='anthony',
    maintainer_email='anthony@todo.todo',
    description='MEN401 project package',
    license='TODO',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
        'path_planner_node = men401_test.path_planner_node:main',
	'path_controller_node = men401_test.path_controller_node:main',]},
)
