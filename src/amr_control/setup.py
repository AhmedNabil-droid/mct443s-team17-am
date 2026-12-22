from setuptools import find_packages, setup

package_name = 'amr_control'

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
    description='Control nodes for Team 17 AMR',
    license='Apache-2.0',
    entry_points={
        'console_scripts': [
            'controller_node = amr_control.controller_node:main',
            'esp32_base_node = amr_control.esp32_base_node:main',
        ],
    },
)
