from setuptools import find_packages, setup
import os
from glob import glob
from setuptools import setup
package_name = 'my_robot_bringup'

setup(
    name=package_name,
    version='0.0.0',
    packages=[package_name],
    #packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages',
            ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob(os.path.join('launch', '*launch.py'))),
        (os.path.join('share', package_name, 'config'), glob(os.path.join('config', '*.yaml'))),
        (os.path.join('share', package_name, 'mybot_urdf'), glob(os.path.join('mybot_urdf', '*.xacro'))),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='robotic1',
    maintainer_email='robotic1@todo.todo',
    description='TODO: Package description',
    license='TODO: License declaration',
    extras_require={
        'test': [
            'pytest',
        ],
    },
    # trong file setup.py
    entry_points={
        'console_scripts': [
            'serial_bridge = my_robot_bringup.serial_bridge_node:main', # Thêm dòng này
        ],
    },
)
