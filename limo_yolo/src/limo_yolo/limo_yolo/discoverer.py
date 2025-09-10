#!/usr/bin/env python3
import time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist
from geometry_msgs.msg import PointStamped

class Discoverer(Node):
    def __init__(self):
        super().__init__("discoverer")
        self.declare_parameter("yaw_speed", 0.6)
        self.declare_parameter("timeout_no_target", 0.8)  # seconds since last target to start spinning
        self.pub = self.create_publisher(Twist, "/cmd_vel_explore", 10)
        self.last_target_t = 0.0
        self.create_subscription(PointStamped, "/target_3d", self.on_target, 10)
        self.create_timer(0.05, self.on_timer)

    def on_target(self, _msg): self.last_target_t = time.time()

    def on_timer(self):
        if time.time() - self.last_target_t > float(self.get_parameter("timeout_no_target").value):
            t = Twist(); t.angular.z = float(self.get_parameter("yaw_speed").value)
            self.pub.publish(t)
        # else be silent to let higher-priority controller win

def main():
    rclpy.init(); n = Discoverer()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.shutdown()
if __name__ == "__main__": main()
