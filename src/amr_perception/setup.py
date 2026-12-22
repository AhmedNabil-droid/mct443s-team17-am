from setuptools import find_packages, setup

package_name = 'amr_perception'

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
    maintainer='nabil',
    maintainer_email='team17@mct443s.edu',
    description='Perception nodes for Team 17 AMR',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'lane_detector_node = amr_perception.lane_detector_node:main',
            'obstacle_detector_node = amr_perception.obstacle_detector_node:main',
            'esp32_cam_node = amr_perception.esp32_cam_node:main',
        ],
    },
)
