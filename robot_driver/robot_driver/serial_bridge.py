import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
import serial
import math

class SerialBridge(Node):
    def __init__(self):
        super().__init__('serial_bridge')
        
        # Serial connection
        self.serial_port = serial.Serial('/dev/ttyUSB0', 115200, timeout=0.1)
        
        # Publishers
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Subscribers
        self.cmd_vel_sub = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
        
        # Timer để đọc serial
        self.timer = self.create_timer(0.02, self.read_serial)  # 50Hz
        
    def cmd_vel_callback(self, msg):
        # Gửi lệnh xuống ESP32
        cmd = f"Cmd:{msg.linear.x},{msg.angular.z}\n"
        self.serial_port.write(cmd.encode())
        
    def read_serial(self):
        if self.serial_port.in_waiting:
            line = self.serial_port.readline().decode().strip()
            if line.startswith("Odom:"):
                self.parse_odometry(line)
    
    def parse_odometry(self, line):
        try:
            data = line.replace("Odom:", "").split(",")
            x, y, theta = float(data[0]), float(data[1]), float(data[2])
            vx, wz = float(data[3]), float(data[4])
            
            # Publish Odometry
            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_link'
            
            odom.pose.pose.position.x = x
            odom.pose.pose.position.y = y
            odom.pose.pose.orientation.z = math.sin(theta / 2.0)
            odom.pose.pose.orientation.w = math.cos(theta / 2.0)
            
            odom.twist.twist.linear.x = vx
            odom.twist.twist.angular.z = wz
            
            self.odom_pub.publish(odom)
            
            # Publish TF
            t = TransformStamped()
            t.header.stamp = self.get_clock().now().to_msg()
            t.header.frame_id = 'odom'
            t.child_frame_id = 'base_link'
            t.transform.translation.x = x
            t.transform.translation.y = y
            t.transform.rotation.z = math.sin(theta / 2.0)
            t.transform.rotation.w = math.cos(theta / 2.0)
            self.tf_broadcaster.sendTransform(t)
            
        except Exception as e:
            self.get_logger().error(f'Parse error: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
