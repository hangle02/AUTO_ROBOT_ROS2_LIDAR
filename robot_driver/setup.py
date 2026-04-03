from setuptools import find_packages, setup

package_name = 'robot_driver'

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
    maintainer='robotic1',
    maintainer_email='robotic1@todo.todo',
    description='Robot driver for ESP32 serial communication',
    license='Apache License 2.0',
    extras_require={
        'test': [
            'pytest',
        ],
    }, 
    entry_points={
        'console_scripts': [
            'serial_bridge = robot_driver.serial_bridge:main',
        ],
    },
)
