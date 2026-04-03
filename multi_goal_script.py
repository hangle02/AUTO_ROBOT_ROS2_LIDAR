import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped
import time
import subprocess
import math


PC_USER = "adir"
PC_IP = "10.144.232.220"
REMOTE_SCRIPT_PATH = "/home/adir/audio.script.py"


def trigger_remote_audio():
    """
    Sends a 'fire-and-forget' SSH signal to the PC to play audio.
    """
    # 1. export XDG_RUNTIME_DIR: Allows SSH to access the PC's audio server
    # 2. nohup ... &: Runs in background, disconnects immediately
    remote_cmd = (
        f"export XDG_RUNTIME_DIR=/run/user/$(id -u); "
        f"nohup python3 {REMOTE_SCRIPT_PATH} > /dev/null 2>&1 &"
    )
    
    ssh_command = [
        "ssh",
        "-o", "BatchMode=yes", 
        "-o", "ConnectTimeout=5",
        f"{PC_USER}@{PC_IP}",
        remote_cmd
    ]

    try:
        print(f"🔊 Sending audio signal to {PC_IP}...")
        subprocess.run(ssh_command, timeout=5)
    except Exception as e:
        print(f"❌ Failed to trigger audio: {e}")


def main():
    # 1. Khởi tạo ROS 2
    rclpy.init()
    
    # 2. Khởi tạo Navigator
    navigator = BasicNavigator()

    # 3. Đợi Nav2 khởi động
    print("⏳ Đang đợi Nav2 khởi động hoàn tất...")
    navigator.waitUntilNav2Active()
    print("✅ Nav2 đã sẵn sàng!")

    # =========================================================
    # CẤU HÌNH DANH SÁCH CÁC ĐIỂM ĐẾN (WAYPOINTS)
    # =========================================================
    goals_data = [
        {'x': 2.26, 'y': -0.16, 'yaw': 0.0, 'name': 'Điểm A'},
        {'x': -4.5, 'y': 3.8, 'yaw': 90.0, 'name': 'Điểm B'},
        {'x': 0.0, 'y': 0.0, 'yaw': 180.0, 'name': 'Về nhà'}  # Đã sửa tọa độ
    ]
    
    goal_poses = []
    
    # Chuyển đổi dữ liệu thô thành PoseStamped
    for data in goals_data:
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = navigator.get_clock().now().to_msg()
        goal_pose.pose.position.x = data['x']
        goal_pose.pose.position.y = data['y']
        goal_pose.pose.position.z = 0.0
        
        # Chuyển yaw (độ) sang quaternion hợp lệ
        yaw_rad = math.radians(data['yaw'])
        goal_pose.pose.orientation.x = 0.0
        goal_pose.pose.orientation.y = 0.0
        goal_pose.pose.orientation.z = math.sin(yaw_rad / 2.0)
        goal_pose.pose.orientation.w = math.cos(yaw_rad / 2.0)
        
        goal_poses.append(goal_pose)

    # =========================================================
    # VÒNG LẶP ĐIỀU HƯỚNG
    # =========================================================
    for i, goal in enumerate(goal_poses):
        target_name = goals_data[i]['name']
        print(f"\n🚀 Đang di chuyển đến: {target_name} ...")
        
        # --- RA LỆNH DI CHUYỂN ---
        navigator.goToPose(goal)

        # --- CHỜ ĐẾN NƠI ---
        while not navigator.isTaskComplete():
            # feedback = navigator.getFeedback()
            pass

        # --- KIỂM TRA KẾT QUẢ ---
        result = navigator.getResult()
        
        if result == TaskResult.SUCCEEDED:
            print(f"✅ Đã đến {target_name} thành công!")
            
            # === THỰC HIỆN HÀNH ĐỘNG MỚI (REMOTE AUDIO) ===
            trigger_remote_audio()
            
            # Dừng lại 3 giây để giám khảo thấy robot đang đứng yên và nghe âm thanh
            time.sleep(3) 
            
        elif result == TaskResult.CANCELED:
            print(f"⚠️ Nhiệm vụ đến {target_name} bị hủy.")
            break
        elif result == TaskResult.FAILED:
            print(f"❌ Thất bại! Không thể đến {target_name}.")
            break

    # =========================================================
    # KẾT THÚC
    # =========================================================
    print("\n🏁 Đã hoàn thành lộ trình!")
    navigator.lifecycleShutdown()
    exit(0)


if __name__ == '__main__':
    main()
