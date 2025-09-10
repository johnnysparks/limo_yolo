#!/usr/bin/env python3
import time, rclpy
from rclpy.node import Node
from std_msgs.msg import String, UInt8
from geometry_msgs.msg import PointStamped, Twist
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker

IDLE, DISCOVER, LOCALIZE, TRACK, BOOP = 0,1,2,3,4

class StateMgr(Node):
    def __init__(self):
        super().__init__("state_manager")
        self.declare_parameter("fresh_target_sec", 0.8)
        self.declare_parameter("fresh_cmd_sec", 0.2)

        self.last_has_target = False
        self.t_has_target = 0.0
        self.t_target_raw = 0.0        # /target_3d
        self.t_target_trk = 0.0        # /target_3d_tracked
        self.t_cmd_boop = 0.0
        self.t_cmd_explore = 0.0

        self.sub_has   = self.create_subscription(Bool, "/has_target", self.on_has, 10)
        self.sub_raw   = self.create_subscription(PointStamped, "/target_3d", self.on_raw, 10)
        self.sub_trk   = self.create_subscription(PointStamped, "/target_3d_tracked", self.on_trk, 10)
        self.sub_boop  = self.create_subscription(Twist, "/cmd_vel_boop", self.on_boop, 10)
        self.sub_expl  = self.create_subscription(Twist, "/cmd_vel_explore", self.on_explore, 10)

        self.pub_state = self.create_publisher(String, "/behavior_state", 1)
        self.pub_id    = self.create_publisher(UInt8, "/behavior_state_id", 1)
        self.pub_evt   = self.create_publisher(String, "/behavior_event", 10)
        self.pub_mark  = self.create_publisher(Marker, "/behavior_state_marker", 1)

        self.state = None
        self.timer = self.create_timer(0.1, self.tick)  # 10 Hz

    def on_has(self, m: Bool):
        now = time.time()
        if m.data and not self.last_has_target:
            self.pub_evt.publish(String(data="found_target"))
        if not m.data and self.last_has_target:
            self.pub_evt.publish(String(data="lost_target"))
        self.last_has_target = m.data
        self.t_has_target = now

    def on_raw(self, _): self.t_target_raw = time.time()
    def on_trk(self, _): self.t_target_trk = time.time()
    def on_boop(self, t: Twist):
        if abs(t.linear.x)+abs(t.angular.z) > 1e-6:
            self.t_cmd_boop = time.time()
    def on_explore(self, t: Twist):
        if abs(t.linear.x)+abs(t.angular.z) > 1e-6:
            self.t_cmd_explore = time.time()

    def tick(self):
        now = time.time()
        fresh_target = (now - max(self.t_target_raw, self.t_target_trk)) < self.get_parameter("fresh_target_sec").value
        fresh_tracked = (now - self.t_target_trk) < self.get_parameter("fresh_target_sec").value
        booping = (now - self.t_cmd_boop) < self.get_parameter("fresh_cmd_sec").value
        exploring = (now - self.t_cmd_explore) < self.get_parameter("fresh_cmd_sec").value

        # Derive state with simple priority
        if booping:
            st = BOOP; name = "boop"
        elif fresh_tracked and self.last_has_target:
            st = TRACK; name = "track"
        elif fresh_target and not fresh_tracked:
            st = LOCALIZE; name = "localize"
        elif exploring:
            st = DISCOVER; name = "discover"
        else:
            st = IDLE; name = "idle"

        if st != self.state:
            self.state = st
            self.pub_state.publish(String(data=name))
            self.pub_id.publish(UInt8(data=st))
            # marker for RViz (in map if you have it; otherwise leave frame empty)
            m = Marker()
            m.header.frame_id = ""
            m.header.stamp = self.get_clock().now().to_msg()
            m.ns = "behavior"; m.id = 0
            m.type = Marker.TEXT_VIEW_FACING; m.action = Marker.ADD
            m.pose.orientation.w = 1.0
            m.pose.position.z = 1.2
            m.scale.z = 0.3
            m.color.r, m.color.g, m.color.b, m.color.a = 0.9, 0.9, 0.1, 1.0
            m.text = f"STATE: {name.upper()}"
            self.pub_mark.publish(m)

def main():
    rclpy.init(); n = StateMgr()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.shutdown()

if __name__ == "__main__":
    main()
