from setuptools import find_packages, setup

package_name = 'imu_visualization'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='solusi247',
    maintainer_email='solusi247@todo.todo',
    description='IMU 3D Visualization using ROS 2 and RViz2',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'imu_node = imu_visualization.imu_node:main',
        ],
    },
)
