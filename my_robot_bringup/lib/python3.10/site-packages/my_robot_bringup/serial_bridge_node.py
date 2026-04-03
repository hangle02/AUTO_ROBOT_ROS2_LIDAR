import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster
from geometry_msgs.msg import TransformStamped
from std_msgs.msg import Bool
from sensor_msgs.msg import JointState
from tf_transformations import quaternion_from_euler

import serial
import time
import math

class SerialBridgeNode(Node):
    def __init__(self):
        super().__init__('serial_bridge_node')

        # --- CẤU HÌNH SERIAL (Tùy chỉnh nếu cần) ---
        self.declare_parameter('serial_port', '/dev/ttyUSB0')
        self.declare_parameter('baud_rate', 115200)
        self.serial_port = self.get_parameter('serial_port').get_parameter_value().string_value
        self.baud_rate = self.get_parameter('baud_rate').get_parameter_value().integer_value
        
        # --- CẤU HÌNH ROS 2 ---
        self.odom_publisher = self.create_publisher(Odometry, 'odom', 10)
        self.create_subscription(Twist, 'cmd_vel', self.cmd_vel_callback, 10)
        self.joint_pub = self.create_publisher(JointState, 'joint_states', 10)

        # 2. Nhận lệnh còi (MỚI)
        # Topic tên là '/buzzer_cmd', kiểu dữ liệu Bool (True/False)
        self.create_subscription(Bool, 'buzzer_cmd', self.buzzer_callback, 10)
        
        # Broadcaster cho tf (biến đổi khung tọa độ)
        self.tf_broadcaster = TransformBroadcaster(self)

        # Cấu hình Timer cho việc đọc Serial liên tục (đảm bảo không bị block)
        # Tần suất đọc nên cao hơn tần suất gửi Odom của ESP32 (ví dụ: 100Hz)
        self.serial_timer = self.create_timer(0.01, self.read_serial_data)

        # --- KHỞI TẠO SERIAL ---
        try:
            self.ser = serial.Serial(
                port=self.serial_port, 
                baudrate=self.baud_rate, 
                timeout=0.01 # Timeout nhỏ để không làm block node
            )
            self.get_logger().info(f'Serial port {self.serial_port} opened successfully.')
        except serial.SerialException as e:
            self.get_logger().error(f'Failed to open serial port {self.serial_port}: {e}')
            self.ser = None

   # HÀM XỬ LÝ CÒI / LOA (MỚI)
    # ====================================================================
    def buzzer_callback(self, msg: Bool):
        """Khi nhận được True từ topic /buzzer_cmd, gửi lệnh BEEP xuống ESP32"""
        if self.ser and self.ser.is_open:
            if msg.data: # Nếu data là True
                cmd = "Cmd:BEEP\n"
                try:
                    self.ser.write(cmd.encode('utf-8'))
                    self.get_logger().info('Sent BEEP command to ESP32')
                except Exception as e:
                    self.get_logger().error(f'Serial write error (Buzzer): {e}')
    # ====================================================================
    # 1. HÀM NHẬN LỆNH TỪ ROS 2 (/cmd_vel) VÀ GỬI QUA SERIAL
    # ====================================================================

    def cmd_vel_callback(self, msg: Twist):
        """Nhận Twist message và chuyển thành chuỗi Serial gửi tới ESP32."""
        if self.ser and self.ser.is_open:
            linear_x = msg.linear.x
            angular_z = msg.angular.z
            
            # Định dạng chuỗi Serial khớp với ESP32: Cmd:<linear_x>,<angular_z>\n
            serial_cmd = f"Cmd:{linear_x:.3f},{angular_z:.3f}\n"
            
            try:
                self.ser.write(serial_cmd.encode('utf-8'))
            except serial.SerialTimeoutException:
                self.get_logger().warn('Serial write timed out.')
            except serial.SerialException as e:
                self.get_logger().error(f'Serial write error: {e}')
                
        self.get_logger().info(f'Sent: {serial_cmd.strip()}')

    # ====================================================================
    # 2. HÀM ĐỌC DỮ LIỆU TỪ SERIAL VÀ XUẤT BẢN ODOMETRY (/odom)
    # ====================================================================

    def read_serial_data(self):
        """Đọc dữ liệu từ Serial và xử lý gói Odometry."""
        if not self.ser or not self.ser.is_open:
            return

        try:
            # Đọc dòng (kết thúc bằng '\n')
            # Thử đọc một lượng byte tối đa để không bỏ sót, sau đó decode
            raw_line = self.ser.readline()
            if not raw_line:
                return
            
            line = raw_line.decode('utf-8').strip()
        except UnicodeDecodeError:
            self.get_logger().warn("Decode Error: Received non-UTF-8 bytes.")
            return
        except Exception:
            return

        # Kiểm tra prefix 'Odom:'
        if line.startswith("Odom:"):
            # DEBUG MỚI: In ra chuỗi Odom đã được strip trước khi parsing
            self.get_logger().debug(f"Received Odom RAW: {line}")
            
            try:
                # Xóa prefix và tách các giá trị
                data_str = line[5:]
                parts = data_str.split(',')
                
                if len(parts) == 5:
                    x, y, theta, linear_vel, angular_vel = map(float, parts)
                    # DEBUG: In ra theta nhận được
                    #self.get_logger().info(f"Received Theta: {theta}")
                    self.publish_odom(x, y, theta, linear_vel, angular_vel)
                else:
                    self.get_logger().warn(f"Received malformed Odom data (part count mismatch): {line}")
            except ValueError:
                # DEBUG MỚI: In lỗi nếu không chuyển đổi được sang float
                self.get_logger().error(f"Failed to parse Odom floats (ValueError): {line}")
            except Exception as e:
                self.get_logger().error(f"Error processing Odom: {e}")
        elif line: # Nếu không phải Odom, và không phải dòng trống, có thể là log debug từ ESP32
             self.get_logger().debug(f"Other Serial Data: {line}")


    # ====================================================================
    # 3. HÀM XUẤT BẢN ODOM VÀ TF
    # ====================================================================
    
    def publish_odom(self, x, y, theta, linear_vel, angular_vel):
        """Tạo và xuất bản thông điệp Odometry và Transform."""
        
        current_time = self.get_clock().now().to_msg()
        
        # --- 3a. Xuất bản TF (odom -> base_link) ---
        t = TransformStamped()
        t.header.stamp = current_time
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_link'
        
        t.transform.translation.x = x
        t.transform.translation.y = y
        t.transform.translation.z = 0.0
        
        # Chuyển góc theta (yaw) thành Quaternion
        q = self.euler_to_quaternion(0, 0, theta)
        t.transform.rotation.x = q[0]
        t.transform.rotation.y = q[1]
        t.transform.rotation.z = q[2]
        t.transform.rotation.w = q[3]

        self.tf_broadcaster.sendTransform(t)

        # --- 3b. Xuất bản Odometry Message (/odom) ---
        odom = Odometry()
        odom.header.stamp = current_time
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_link'

        # Pose (Vị trí)
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation = t.transform.rotation
        
        # Covariance (Thiết lập ma trận đồng phương sai chuẩn)
        odom.pose.covariance = [0.1, 0.0, 0.0, 0.0, 0.0, 0.0, 
                                0.0, 0.1, 0.0, 0.0, 0.0, 0.0, 
                                0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 
                                0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 
                                0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 
                                0.0, 0.0, 0.0, 0.0, 0.0, 0.01]

        # Twist (Vận tốc)
        odom.twist.twist.linear.x = linear_vel
        odom.twist.twist.angular.z = angular_vel
        odom.twist.covariance = [
            0.01, 0.0, 0.0, 0.0, 0.0, 0.0,  # vx (Tin tưởng cao)
            0.0, 0.01, 0.0, 0.0, 0.0, 0.0,  # vy
            0.0, 0.0, 0.01, 0.0, 0.0, 0.0,  # vz
            0.0, 0.0, 0.0, 0.01, 0.0, 0.0,  # vroll
            0.0, 0.0, 0.0, 0.0, 0.01, 0.0,  # vpitch
            0.0, 0.0, 0.0, 0.0, 0.0, 0.05   # vyaw (Tin tưởng cao)
        ]

        self.odom_publisher.publish(odom)
        js = JointState()
        js.header.stamp = current_time
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [0.0, 0.0]  # Hoặc tính từ encoder
        self.joint_pub.publish(js)

    # --- HÀM HỖ TRỢ CHUYỂN EULER SANG QUATERNION ---
    def euler_to_quaternion(self, roll, pitch, yaw):
        '''
        """Chuyển đổi góc Euler (radian) sang Quaternion."""
        cy = math.cos(yaw * 0.5)
        sy = math.sin(yaw * 0.5)
        cp = math.cos(pitch * 0.5)
        sp = math.sin(pitch * 0.5)
        cr = math.cos(roll * 0.5)
        sr = math.sin(roll * 0.5)

        # ROS convention is (x, y, z, w)
        return [
            cy * sp * cr + sy * cp * sr,  # x
            sy * sp * cr - cy * cp * sr,  # y
            cy * cp * sr - sy * sp * cr,  # z
            cy * cp * cr + sy * sp * sr   # w
        ]'''
        return quaternion_from_euler(roll, pitch, yaw)



def main(args=None):
    # Khởi tạo rclpy với mức log debug để thấy các thông báo debug mới
    rclpy.init(args=args) 
    serial_bridge_node = SerialBridgeNode()
    
    # Sử dụng Executor để xử lý các callback và timer
    rclpy.spin(serial_bridge_node)

    # Cleanup
    serial_bridge_node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()