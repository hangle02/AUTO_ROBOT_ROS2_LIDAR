import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration

def generate_launch_description():
    # 1. Định nghĩa đường dẫn
    pkg_my_robot = get_package_share_directory('my_robot_bringup')
    pkg_nav2 = get_package_share_directory('nav2_bringup')

    # Đường dẫn file Map và Params
    # LƯU Ý: Sửa tên file map đúng với tên bạn đã lưu (ví dụ my_map.yaml)
    #map_file_path = os.path.join(pkg_my_robot, 'maps', 'my_map1.yaml')
    map_file_path = '/home/robotic1/ros2_ws/src/my_robot_bringup/maps/mks2_map.yaml'
    params_file_path = os.path.join(pkg_my_robot, 'config', 'my_nav2_params.yaml')

    # 2. Cấu hình Nav2
    # Chúng ta sử dụng 'bringup_launch.py' có sẵn của Nav2
    # Nó sẽ tự động chạy AMCL (định vị) và Navigation Stack
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(pkg_nav2, 'launch', 'bringup_launch.py')
        ),
        launch_arguments={
            'map': map_file_path,
            'params_file': params_file_path,
            'use_sim_time': 'false', # Chạy robot thật phải là false
            'log_level': 'info'
        }.items()
    )

    return LaunchDescription([
        nav2_launch
    ])