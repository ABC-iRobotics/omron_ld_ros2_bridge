import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PointStamped, PoseStamped, TransformStamped, Twist, PoseWithCovarianceStamped
from nav_msgs.msg import Path
from tf2_ros import TransformBroadcaster
from tf2_ros.static_transform_broadcaster import StaticTransformBroadcaster
import socket
import time
import math
import threading

class OmronFullBridge(Node):
    def __init__(self):
        super().__init__('omron_full_bridge')
        
        # System and Network Settings 
        self.robot_ip = "10.8.9.130" 
        self.robot_port = 7171
        self.robot_password = "omron"
        
        # Calibration Values (Offset) 
        self.offset_x = 19537
        self.offset_y = 1177

        # State Variables for Telemetry
        self.last_battery_log_time = 0.0
        self.last_robot_mode = ""

        # TF Broadcaster Initialization
        # Dynamic TF (continuous movement on the map)
        self.tf_broadcaster = TransformBroadcaster(self)
        
        # Static TF (physical position of the sensors on the robot)
        self.tf_static_broadcaster = StaticTransformBroadcaster(self)
        self.publish_static_transforms() # Runs once at startup

        # Subscribing to RViz navigation commands
        self.sub_click = self.create_subscription(
            PointStamped, '/clicked_point', self.click_callback, 10)
            
        self.sub_goal = self.create_subscription(
            PoseStamped, '/goal_pose', self.pose_callback, 10)
        
        # RViz '2D Pose Estimate' button (Localization)
        self.sub_initial = self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self.initial_pose_callback, 10)
        
        
        # Velocity and Path Subscriptions
        self.sub_cmd_vel = self.create_subscription(
            Twist, '/cmd_vel', self.cmd_vel_callback, 10)
            
        self.sub_path = self.create_subscription(
            Path, '/omron_waypoints', self.path_callback, 10)
        
        # Velocity emulation variables
        self.target_linear_v = 0.0
        self.target_angular_w = 0.0
        self.last_cmd_vel_time = self.get_clock().now()
        self.emulation_timer = self.create_timer(0.2, self.teleop_emulation_loop)
           
        # Starting Telemetry Background Thread
        self.telemetry_thread = threading.Thread(target=self.telemetry_loop, daemon=True)
        self.telemetry_thread.start()

        # Cruise control variables and timer
        self.target_linear_v = 0.0
        self.target_angular_w = 0.0
        self.current_omron_x = 0.0
        self.current_omron_y = 0.0
        self.current_omron_th = 0.0
        # 2 Hz timer (updates the target every 0.5 seconds)
        self.emulation_timer = self.create_timer(0.5, self.teleop_emulation_loop)
        
        self.get_logger().info('Omron Unified Bridge started. Kinematic tree (TF) configured.')

    def publish_static_transforms(self):
        """Defining the physical structure of the robot (Kinematic Tree)"""
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        
        # The parent is the robot's axis of rotation (center of the wheels)
        t.header.frame_id = 'base_link'    
        # The child is the laser scanner (LiDAR)
        t.child_frame_id = 'laser_frame'   
        
        # LD-90x specific physical offsets (in meters)
        t.transform.translation.x = 0.187  # 18.7 cm forward
        t.transform.translation.y = 0.0    # Exactly in the center
        t.transform.translation.z = 0.190  # 19 cm high off the floor
        
        # Orientation (no rotation relative to the robot's body)
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0
        
        # Broadcasting static transform
        self.tf_static_broadcaster.sendTransform(t)

    def quaternion_to_yaw(self, q):
        """Helper function: Converting Quaternion to Euler angle (Yaw/Z-axis)."""
        siny_cosp = 2 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
        return math.degrees(math.atan2(siny_cosp, cosy_cosp))

    def euler_to_quaternion(self, yaw_rad):
        """Helper function: Converting Euler angle to ROS quaternion."""
        return (0.0, 0.0, math.sin(yaw_rad / 2.0), math.cos(yaw_rad / 2.0))

    def send_to_omron(self, command):
        """Sending navigation commands via ad-hoc TCP connection."""
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.settimeout(1.5)
                s.connect((self.robot_ip, self.robot_port))
                s.recv(1024) 
                s.sendall(f"{self.robot_password}\r\n".encode())
                time.sleep(0.5) 
                s.settimeout(0.3)
                while True:
                    try: s.recv(4096)
                    except socket.timeout: break 
                s.sendall(f"{command}\r\n".encode())
                self.get_logger().info(f'Command sent: {command}')
                time.sleep(0.3)
                valasz = s.recv(1024).decode('utf-8', errors='ignore')
                self.get_logger().info(f'Robot válasza: {valasz.strip()}')
        except Exception as e:
            self.get_logger().error(f'TCP error when sending command: {e}')

    def telemetry_loop(self):
        """Continuous background thread for querying the robot's current position and status."""
        while rclpy.ok():
            try:
                with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                    s.settimeout(3.0)
                    s.connect((self.robot_ip, self.robot_port))
                    
                    # Verification
                    s.recv(1024)
                    s.sendall(f"{self.robot_password}\r\n".encode())
                    time.sleep(0.5)
                    
                    s.settimeout(0.5)
                    try:
                        while s.recv(4096): pass
                    except socket.timeout:
                        pass
                        
                    s.settimeout(2.0)
                    sf = s.makefile('r', encoding='utf-8', errors='ignore')
                    self.get_logger().info('Telemetry connected. Reading data continuously...')
                    
                    # Main reading loop
                    while rclpy.ok():
                        s.sendall(b"status\r\n")
                        
                        charge = "N/A"
                        temp = "N/A"
                        status_str = "N/A"
                        
                        try:
                            while rclpy.ok():
                                line = sf.readline()
                                if not line:
                                    break
                                line = line.strip()
                                
                                if line.startswith("Location:"):
                                    parts = line.split()
                                    if len(parts) >= 4:
                                        self.process_location(float(parts[1]), float(parts[2]), float(parts[3]))
                                elif line.startswith("StateOfCharge:"):
                                    charge = line.split(":")[1].strip()
                                elif line.startswith("Status:"):
                                    status_str = line.split(":")[1].strip()
                                elif line.startswith("Temperature:"):
                                    temp = line.split(":")[1].strip()
                                    # Since this is the last relevant data, we exit the reading process.
                                    break 
                                    
                        except socket.timeout:
                            pass
                        
                        self.process_telemetry(charge, temp, status_str)
                        time.sleep(0.5) # Request
                        
            except Exception as e:
                self.get_logger().error(f'Telemetry connection error: {e}. Retrying in 3 seconds...')
                time.sleep(3.0)

    def process_location(self, x_omron, y_omron, th_omron):
        """Converting Omron coordinates back into ROS 2 Frame (TF) format."""

        # Saving current position
        self.current_omron_x = x_omron
        self.current_omron_y = y_omron
        self.current_omron_th = th_omron

        # Axis swapping and scaling (mm → m), plus offset correction.
        x_ros = (y_omron - self.offset_y) / 1000.0
        y_ros = (x_omron - self.offset_x) / -1000.0
        
        # 90-degree angle correction
        yaw_ros_rad = math.radians(th_omron - 90.0)
        
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = 'map'
        t.child_frame_id = 'base_link'
        
        t.transform.translation.x = x_ros
        t.transform.translation.y = y_ros
        t.transform.translation.z = 0.0
        
        qx, qy, qz, qw = self.euler_to_quaternion(yaw_ros_rad)
        t.transform.rotation.x = qx
        t.transform.rotation.y = qy
        t.transform.rotation.z = qz
        t.transform.rotation.w = qw
        
        # Publishing position
        self.tf_broadcaster.sendTransform(t)

    def process_telemetry(self, charge, temp, status):
        """Logging telemetry data in the terminal."""
        current_time = time.time()
        # If the state changes (e.g., Driving → Stopped), we print it immediately.
        if status != self.last_robot_mode and status != "N/A":
            self.get_logger().info(f'State change: {status}')
            self.last_robot_mode = status

        # Logging battery and temperature every minute.
        if current_time - self.last_battery_log_time >= 60.0 and charge != "N/A":
            self.get_logger().info(f'System status: Akku: {charge}%, Temperature: {temp}°C')
            self.last_battery_log_time = current_time

    def click_callback(self, msg):
        """Handling RViz “Publish Point” button."""
        x_omron = int((msg.point.y * -1000) + self.offset_x)
        y_omron = int((msg.point.x * 1000) + self.offset_y)
        self.send_to_omron(f"gotoPoint {x_omron} {y_omron} 0")

    def pose_callback(self, msg):
        """Handling RViz “2D Goal Pose” button (position and orientation)."""
        x_omron = int((msg.pose.position.y * -1000) + self.offset_x)
        y_omron = int((msg.pose.position.x * 1000) + self.offset_y)
        
        raw_yaw = self.quaternion_to_yaw(msg.pose.orientation)
        heading_omron = int(raw_yaw + 90)
        
        # Angle normalization to the range -180° to +180°.
        while heading_omron > 180: heading_omron -= 360
        while heading_omron < -180: heading_omron += 360
        
        self.send_to_omron(f"gotoPoint {x_omron} {y_omron} {heading_omron}")
    
    def cmd_vel_callback(self, msg):
        """It only stores the desired speed for the cruise control."""
        # We store the incoming speed values in variables.
        self.target_linear_v = msg.linear.x
        self.target_angular_w = msg.angular.z

    def teleop_emulation_loop(self):
        """Cruise control algorithm: shifting the gotoPoint target ahead of the robot."""
        # We only send a command if there is a speed demand (at least 0.01 m/s)
        if abs(self.target_linear_v) > 0.01:
            try:
                # 1. We determine how far the target point should be (e.g. 400 mm).
                lookahead_dist = 400.0 
                
                # 2. Conversion of Omron heading angle to radians for calculation.
                # These values must be saved in process_location!
                rad_th = math.radians(self.current_omron_th)
                
                # 3. We calculate the new X and Y coordinates based on the robot’s heading.
                target_x = int(self.current_omron_x + lookahead_dist * math.cos(rad_th))
                target_y = int(self.current_omron_y + lookahead_dist * math.sin(rad_th))
                
                # 4. We send the operational navigation command.
                # The angle remains the robot’s current heading so it moves straight forward.
                self.send_to_omron(f"gotoPoint {target_x} {target_y} {int(self.current_omron_th)}")
                
            except AttributeError:
                # If the first position data has not yet arrived from Omron, wait.
                pass

    def path_callback(self, msg):
        """Path following (Waypoint Navigation).
        Concatenating ROS Path message points into a single ARCL path command."""
        
        if not msg.poses:
            self.get_logger().warning("Empty path received!")
            return
            
        path_coords = []
        for pose_stamped in msg.poses:
            # Coordinate transformation and offset correction (same as for goal_pose).
            x_omron = int((pose_stamped.pose.position.y * -1000) + self.offset_x)
            y_omron = int((pose_stamped.pose.position.x * 1000) + self.offset_y)
            
            # Format: "X Y"
            path_coords.append(f"{x_omron} {y_omron}")
            
        # Concatenating the points after the keyword "path".
        command_str = "path " + " ".join(path_coords)
        
        self.send_to_omron(command_str)
        self.get_logger().info(f'Route sent {len(msg.poses)} to Omron (with a period).')

    def initial_pose_callback(self, msg):
        """Localization"""
        x_omron = int((msg.pose.pose.position.y * -1000) + self.offset_x)
        y_omron = int((msg.pose.pose.position.x * 1000) + self.offset_y)
        
        q = msg.pose.pose.orientation
        yaw = math.degrees(math.atan2(2*(q.w*q.z + q.x*q.y), 1 - 2*(q.y*q.y + q.z*q.z)))
        heading_omron = int(yaw + 90)
        while heading_omron > 180: heading_omron -= 360
        while heading_omron < -180: heading_omron += 360
        self.send_to_omron(f"localizeToPoint {x_omron} {y_omron} {heading_omron}")

def main(args=None):
    rclpy.init(args=args)
    node = OmronFullBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()