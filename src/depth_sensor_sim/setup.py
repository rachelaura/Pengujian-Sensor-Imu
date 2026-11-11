from setuptools import find_packages, setup

package_name = 'depth_sensor_sim'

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
    description='Synthetic depth sensor DDS QoS benchmark',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'depth_sensor_node = depth_sensor_sim.depth_sensor_node:main',
            'gcs_subscriber_node = '
            'depth_sensor_sim.gcs_subscriber_node:main',
            'depth_benchmark_node = '
            'depth_sensor_sim.depth_benchmark_node:main',
        ],
    },
)
