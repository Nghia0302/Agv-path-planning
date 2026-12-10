from setuptools import find_packages, setup

package_name = 'car_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        ('share/' + package_name + '/launch', [
            'launch/lidar_c1.launch.py',
            'launch/lidar_tf.launch.py',
        ]),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='nghia0302',
    maintainer_email='nghia0302@todo.todo',
    description='Starter bringup package for the autonomous car project.',
    license='Apache-2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    entry_points={
        'console_scripts': [
            'status_node = car_bringup.status_node:main',
            'mqtt_bridge = car_bringup.mqtt_bridge:main',
            'odometry_node = car_bringup.odometry_node:main',
        ],
    },
)
