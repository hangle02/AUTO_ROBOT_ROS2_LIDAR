import rclpy
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult
from geometry_msgs.msg import PoseStamped
import time
import subprocess # Required for the new audio method

PC_USER = "adir"                     # e.g., "ubuntu"
PC_IP = "10.144.232.220"             # Your Controller PC IP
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
        subprocess.run(ssh_command)
    except Exception as e:
        print(f"❌ Failed to trigger audio: {e}")

def main():
    # 1. Initialize ROS 2
    rclpy.init()
    
    # 2. Initialize Navigator
    navigator = BasicNavigator()
    
    # (Removed old buzzer_node logic as we are using SSH now)

    # 3. Wait for Nav2 to startup
    print("⏳ Waiting for Nav2 to finish starting up...")
    navigator.waitUntilNav2Active()
    print("✅ Nav2 is ready!")

    # =========================================================
    # CONFIGURE WAYPOINT LIST
    # =========================================================
    goals_data = [
        {'x': 1.9, 'y': -0.42, 'w': 1.0, 'name': 'Point A'},
        {'x': -5.5, 'y': -2.07, 'w': 0.7, 'name': 'Point B'},
        {'x': -4.0, 'y': 3.9, 'w': 0.6, 'name': 'Home'}
    ]
    
    goal_poses = []
    
    # Convert raw data to PoseStamped
    for data in goals_data:
        goal_pose = PoseStamped()
        goal_pose.header.frame_id = 'map'
        goal_pose.header.stamp = navigator.get_clock().now().to_msg()
        goal_pose.pose.position.x = data['x']
        goal_pose.pose.position.y = data['y']
        goal_pose.pose.orientation.w = float(data['w'])
        goal_pose.pose.orientation.z = 0.0 
        goal_poses.append(goal_pose)

    # =========================================================
    # NAVIGATION LOOP
    # =========================================================
    for i, goal in enumerate(goal_poses):
        target_name = goals_data[i]['name']
        print(f"\n🚀 Moving to: {target_name} ...")
        
        # --- SEND MOVE COMMAND ---
        navigator.goToPose(goal)

        # --- WAIT FOR ARRIVAL ---
        while not navigator.isTaskComplete():
            # feedback = navigator.getFeedback()
            pass

        # --- CHECK RESULT ---
        result = navigator.getResult()
        
        if result == TaskResult.SUCCEEDED:
            print(f"✅ Successfully arrived at {target_name}!")
            
            # === EXECUTE NEW ACTION (REMOTE AUDIO) ===
            trigger_remote_audio()
            
            # Stop for 3 seconds so the judges can see the robot standing still and hear the audio
            time.sleep(3) 
            
        elif result == TaskResult.CANCELED:
            print(f"⚠️ Task to {target_name} was canceled.")
            break
        elif result == TaskResult.FAILED:
            print(f"❌ Failed! Could not reach {target_name}.")
            break

    # =========================================================
    # FINISH
    # =========================================================
    print("\n🏁 Route completed!")
    navigator.lifecycleShutdown()
    exit(0)

if __name__ == '__main__':
    main()
