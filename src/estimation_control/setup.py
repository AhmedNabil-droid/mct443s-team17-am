import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'estimation_control'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='abanoubmedhat',
    maintainer_email='abanoubmedhat@todo.todo',
    description='State estimation and motion control for AMR project',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'estimator_node = estimation_control.estimator_node:main',
            'estimator_node_sim = estimation_control.estimator_node_sim:main',
            'controller_node = estimation_control.controller_node:main',
        ],
    },
)
