#!/usr/bin/env python3
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import PointStamped, Vector3
from std_msgs.msg import Bool
from visualization_msgs.msg import Marker

class Tracker(Node):
    def __init__(self):
        super().__init__("tracker")

        # Params
        self.declare_parameter("in_topic", "/target_3d")
        self.declare_parameter("out_topic", "/target_3d_tracked")
        self.declare_parameter("alpha", 0.4)           # EMA smoothing factor
        self.declare_parameter("max_gap_sec", 0.8)     # drop if stale
        self.declare_parameter("publish_rate_hz", 20.0)
        self.declare_parameter("marker_scale", 0.12)

        in_topic  = self.get_parameter("in_topic").value
        self.out_topic = self.get_parameter("out_topic").value
        self.alpha = float(self.get_parameter("alpha").value)
        self.max_gap = float(self.get_parameter("max_gap_sec").value)
        self.marker_scale = float(self.get_parameter("marker_scale").value)

        qos_default = 10
        qos_sensor = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        self.sub = self.create_subscription(PointStamped, in_topic, self.on_point, qos_sensor)
        self.pub_pt   = self.create_publisher(PointStamped, self.out_topic, qos_default)
        self.pub_vel  = self.create_publisher(Vector3, "/target_velocity", qos_default)
        self.pub_flag = self.create_publisher(Bool, "/has_target", qos_default)
        self.pub_mark = self.create_publisher(Marker, "/target_marker", qos_default)

        self.filtered = None        # (x,y,z), frame_id
        self.last_raw = None        # (x,y,z, t)
        self.last_time = 0.0
        self.timer = self.create_timer(1.0/float(self.get_parameter("publish_rate_hz").value),
                                       self.on_timer)

        self.get_logger().info(f"Tracker listening on {in_topic} → {self.out_topic}")

    def on_point(self, m: PointStamped):
        t = self.get_clock().now().seconds_nanoseconds()
        now = t[0] + t[1]*1e-9

        x, y, z = m.point.x, m.point.y, m.point.z
        if self.filtered is None:
            self.filtered = (x, y, z, m.header.frame_id)
        else:
            fx, fy, fz, fid = self.filtered
            a = self.alpha
            self.filtered = (a*x + (1-a)*fx, a*y + (1-a)*fy, a*z + (1-a)*fz, m.header.frame_id)

        # velocity from raw finite difference (more responsive)
        if self.last_raw is not None:
            lx, ly, lz, lt = self.last_raw
            dt = max(1e-3, now - lt)
            vx, vy, vz = (x-lx)/dt, (y-ly)/dt, (z-lz)/dt
            self._publish_velocity(vx, vy, vz)

        self.last_raw = (x, y, z, now)
        self.last_time = now
        self._publish_flag(True)

    def on_timer(self):
        now = time.time()
        if self.filtered is None or (now - self.last_time) > self.max_gap:
            self._publish_flag(False)
            return

        fx, fy, fz, fid = self.filtered
        pt = PointStamped()
        pt.header.stamp = self.get_clock().now().to_msg()
        pt.header.frame_id = fid
        pt.point.x, pt.point.y, pt.point.z = fx, fy, fz
        self.pub_pt.publish(pt)
        self._publish_marker(fid, fx, fy, fz)

    # ---- helpers
    def _publish_flag(self, val: bool):
        self.pub_flag.publish(Bool(data=val))

    def _publish_velocity(self, vx: float, vy: float, vz: float):
        self.pub_vel.publish(Vector3(x=vx, y=vy, z=vz))

    def _publish_marker(self, frame_id: str, x: float, y: float, z: float):
        m = Marker()
        m.header.frame_id = frame_id
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "target"
        m.id = 0
        m.type = Marker.SPHERE
        m.action = Marker.ADD
        m.pose.orientation.w = 1.0
        m.pose.position.x, m.pose.position.y, m.pose.position.z = x, y, z
        s = self.marker_scale
        m.scale.x = m.scale.y = m.scale.z = s
        m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 1.0, 0.1, 0.9
        self.pub_mark.publish(m)

def main():
    rclpy.init()
    n = Tracker()
    try:
        rclpy.spin(n)
    except KeyboardInterrupt:
        pass
    finally:
        n.destroy_node()
        rclpy.shutdown()

if __name__ == "__main__":
    main()
