#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from geometry_msgs.msg import Twist
from cv_bridge import CvBridge
import cv2
import numpy as np
import threading
import sys
import select
import termios
import tty

class LineFollowerNode(Node):
    def __init__(self):
        super().__init__('line_follower_node')
        
        self.bridge = CvBridge()
        
        self.running = False
        self.last_error = 0.0
        
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',  
            self.image_callback,
            10
        )
        
        self.cmd_vel_pub = self.create_publisher(
            Twist,
            '/cmd_vel',
            10
        )
        
        self.keyboard_timer = self.create_timer(0.1, self.check_keyboard)
        
        self.old_settings = None
        self.configure_terminal()
        
        self.keyboard_thread = threading.Thread(target=self.keyboard_monitor, daemon=True)
        self.keyboard_thread.start()
        
        self.get_logger().info("🚀 Improved Line Follower Node Started. Press 's' to start/stop.")
        
    def configure_terminal(self):
        """Configure terminal for non-blocking keyboard input"""
        try:
            self.old_settings = termios.tcgetattr(sys.stdin)
            tty.setraw(sys.stdin.fileno())
        except Exception as e:
            self.get_logger().warn(f"Could not configure terminal: {e}")
            
    def restore_terminal(self):
        """Restore original terminal settings"""
        if self.old_settings:
            try:
                termios.tcsetattr(sys.stdin, termios.TCSADRAIN, self.old_settings)
            except Exception as e:
                self.get_logger().warn(f"Could not restore terminal: {e}")
                
    def keyboard_monitor(self):
        """Monitor keyboard input in separate thread"""
        while rclpy.ok():
            try:
                if select.select([sys.stdin], [], [], 0.1)[0]:
                    key = sys.stdin.read(1)
                    if key.lower() == 's':
                        self.toggle_running()
                    elif key.lower() == 'q':
                        self.get_logger().info("🛑 Quit command received")
                        break
            except Exception as e:
                pass
                
    def check_keyboard(self):
        """Timer callback for keyboard checking (backup method)"""
        pass
        
    def toggle_running(self):
        """Toggle the running state"""
        self.running = not self.running
        if self.running:
            self.get_logger().info("✅ Line following STARTED")
        else:
            self.get_logger().info("⏹️  Line following STOPPED")
            stop_cmd = Twist()
            self.cmd_vel_pub.publish(stop_cmd)
            
    def image_callback(self, msg):
        """Process camera image and control robot"""
        if not self.running:
            return
            
        try:
            cv_image = self.bridge.imgmsg_to_cv2(msg, "bgr8")
        except Exception as e:
            self.get_logger().error(f"CV Bridge error: {e}")
            return
            
        frame = cv_image
        height, width = frame.shape[:2]
        
        num_bands = 3
        band_height = height // 10
        cx_sum = 0.0
        valid_bands = 0
        
        for i in range(num_bands):
            y_start = height - (i + 1) * band_height
            y_end = height - i * band_height
            
            y_start = max(0, y_start)
            y_end = min(height, y_end)
            
            if y_start >= y_end:
                continue
                
            roi = frame[y_start:y_end, :]
            
            gray = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)
            blurred = cv2.GaussianBlur(gray, (5, 5), 0)
            
            _, binary = cv2.threshold(blurred, 60, 255, cv2.THRESH_BINARY_INV)
            
            kernel = np.ones((3, 3), np.uint8)
            binary = cv2.morphologyEx(binary, cv2.MORPH_CLOSE, kernel, iterations=2)
            
            contours, _ = cv2.findContours(binary, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            
            if contours:
                largest_contour = max(contours, key=cv2.contourArea)
                
                M = cv2.moments(largest_contour)
                if M['m00'] > 0:
                    cx = int(M['m10'] / M['m00'])
                    cx_sum += cx
                    valid_bands += 1
                    
        cmd_vel = Twist()
        
        if valid_bands > 0:
            avg_cx = cx_sum / valid_bands
            error = avg_cx - width / 2
            
            Kp = 0.0025
            Kd = 0.0012
            derivative = error - self.last_error
            self.last_error = error
            
            cmd_vel.linear.x = 0.18
            cmd_vel.angular.z = -Kp * error - Kd * derivative
            
            if abs(error) > 50:  
                self.get_logger().debug(f"🎯 Error: {error:.1f}, Angular: {cmd_vel.angular.z:.3f}")
                
        else:
            self.get_logger().warn("⚠️ Line lost — stopping.")
            cmd_vel.linear.x = 0.0
            cmd_vel.angular.z = 0.0
            self.last_error = 0.0
            
        self.cmd_vel_pub.publish(cmd_vel)
        
    def destroy_node(self):
        """Cleanup when node is destroyed"""
        stop_cmd = Twist()
        self.cmd_vel_pub.publish(stop_cmd)
        
        self.restore_terminal()
        
        self.get_logger().info("🛑 Line Follower Node shutting down")
        super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    
    node = None
    try:
        node = LineFollowerNode()
        
        print("\n" + "="*50)
        print("🤖 LINE FOLLOWER ROBOT CONTROLLER")
        print("="*50)
        print("Commands:")
        print("  's' - Start/Stop line following")
        print("  'q' - Quit program")
        print("="*50)
        print("Waiting for camera feed...")
        print("Press 's' to start following the line!")
        print("="*50 + "\n")
        
        rclpy.spin(node)
        
    except KeyboardInterrupt:
        print("\n🛑 Keyboard interrupt received")
        
    except Exception as e:
        print(f"❌ Unexpected error: {e}")
        
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()
        print("👋 Line Follower Node terminated")

if __name__ == '__main__':
    main()