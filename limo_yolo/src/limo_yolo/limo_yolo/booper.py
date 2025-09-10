#!/usr/bin/env python3
import math, time, rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, PointStamped

class Booper(Node):
    def __init__(self):
        super().__init__("booper")
        self.declare_parameter("standoff", 0.6)
        self.declare_parameter("kp_lin", 0.8)
        self.declare_parameter("kp_ang", 1.2)
        self.declare_parameter("v_lin_max", 0.4)
        self.declare_parameter("v_ang_max", 1.2)
        self.declare_parameter("lost_timeout", 1.0)
        self.pub = self.create_publisher(Twist, "/cmd_vel_boop", 10)
        self.last = None; self.last_t = 0.0
        self.create_subscription(PointStamped, "/target_3d", self.on_pt, 10)
        self.create_timer(0.05, self.on_timer)

    def on_pt(self, m: PointStamped):
        self.last = (m.point.x, m.point.y, m.point.z)
        self.last_t = time.time()

    def on_timer(self):
        if not self.last or time.time() - self.last_t > float(self.get_parameter("lost_timeout").value):
            return  # be silent so discoverer (lower priority) can take over
        X, Y, Z = self.last
        standoff = float(self.get_parameter("standoff").value)
        err_fwd = max(0.0, Z - standoff)
        err_lat = X
        kp_lin = float(self.get_parameter("kp_lin").value)
        kp_ang = float(self.get_parameter("kp_ang").value)
        v = kp_lin * err_fwd
        w = kp_ang * math.atan2(err_lat, max(1e-6, Z))
        v = max(-float(self.get_parameter("v_lin_max").value), min(float(self.get_parameter("v_lin_max").value), v))
        w = max(-float(self.get_parameter("v_ang_max").value), min(float(self.get_parameter("v_ang_max").value), w))
        if err_fwd <= 0.05: v = 0.0
        t = Twist(); t.linear.x = v; t.angular.z = w
        self.pub.publish(t)

def main():
    rclpy.init(); n = Booper()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.shutdown()
if __name__ == "__main__": main()
