import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument
from launch_ros.actions import Node
import xacro

def generate_launch_description():

    # 1. Tên Gói và Tên File Xacro
    pkg_name = 'my_robot_bringup'
    file_subpath = 'mybot_urdf/mybot.xacro'

    # 2. Xử lý file Xacro
    # Tìm đường dẫn tuyệt đối tới file xacro trong thư mục share
    xacro_file = os.path.join(get_package_share_directory(pkg_name), file_subpath)
    # Chuyển đổi xacro thành xml
    robot_description_raw = xacro.process_file(xacro_file).toxml()

    # 3. Cấu hình Node Robot State Publisher
    node_robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description_raw , 'use_sim_time': False}]
    )

    # 4. Trả về Launch Description
    return LaunchDescription([
        node_robot_state_publisher
    ])