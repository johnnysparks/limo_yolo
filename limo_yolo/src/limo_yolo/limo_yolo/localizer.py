#!/usr/bin/env python3
import time, numpy as np, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image, CameraInfo
from vision_msgs.msg import Detection2DArray
from geometry_msgs.msg import PointStamped
from cv_bridge import CvBridge

class Localizer(Node):
    def __init__(self):
        super().__init__("localizer")
        self.declare_parameter("detections_topic", "/detections")
        self.declare_parameter("depth_topic", "/limo/depth_camera_link/depth/image_raw")
        self.declare_parameter("camera_info_topic", "/limo/depth_camera_link/camera_info")
        self.declare_parameter("target_class", "dog")
        self.declare_parameter("min_conf", 0.35)
        self.declare_parameter("bbox_depth_percentile", 20.0)
        self.declare_parameter("frame_id", "camera_depth_optical_frame")

        qos_sensor = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                                history=HistoryPolicy.KEEP_LAST, depth=10)
        self.sub_det   = self.create_subscription(Detection2DArray,
                          self.get_parameter("detections_topic").value, self.on_det, 10)
        self.sub_depth = self.create_subscription(Image,
                          self.get_parameter("depth_topic").value, self.on_depth, qos_sensor)
        self.sub_info  = self.create_subscription(CameraInfo,
                          self.get_parameter("camera_info_topic").value, self.on_info, 10)
        self.pub_pt    = self.create_publisher(PointStamped, "/target_3d", 10)

        self.bridge = CvBridge()
        self.depth = None
        self.fx = self.fy = self.cx = self.cy = None
        self.last_det = None

    def on_info(self, m: CameraInfo):
        self.fx, self.fy, self.cx, self.cy = m.k[0], m.k[4], m.k[2], m.k[5]

    def on_depth(self, m: Image):
        self.depth = self.bridge.imgmsg_to_cv2(m, "32FC1")

    def on_det(self, m: Detection2DArray):
        if self.depth is None or self.fx is None: return
        target = self.get_parameter("target_class").value.lower()
        minc = float(self.get_parameter("min_conf").value)
        best = None; best_area = -1.0
        for d in m.detections:
            if not d.results: continue
            hyp = d.results[0].hypothesis
            if hyp.score < minc: continue
            if target and (hyp.class_id or "").lower() != target: continue
            area = d.bbox.size_x * d.bbox.size_y
            if area > best_area: best, best_area = d, area
        if not best: return

        cxp = int(round(best.bbox.center.position.x))
        cyp = int(round(best.bbox.center.position.y))
        half_w = max(2, int(round(best.bbox.size_x * 0.15)))
        half_h = max(2, int(round(best.bbox.size_y * 0.15)))
        H, W = self.depth.shape[:2]
        x0, x1 = max(0, cxp-half_w), min(W, cxp+half_w)
        y0, y1 = max(0, cyp-half_h), min(H, cyp+half_h)

        roi = self.depth[y0:y1, x0:x1].reshape(-1)
        roi = roi[np.isfinite(roi)]
        roi = roi[(roi > 0.05) & (roi < 10.0)]
        if roi.size < 20: return
        Z = float(np.percentile(roi, float(self.get_parameter("bbox_depth_percentile").value)))
        X = (cxp - self.cx) * Z / self.fx
        Y = (cyp - self.cy) * Z / self.fy

        pt = PointStamped()
        pt.header.stamp = m.header.stamp
        pt.header.frame_id = self.get_parameter("frame_id").value
        pt.point.x, pt.point.y, pt.point.z = X, Y, Z
        self.pub_pt.publish(pt)

def main():
    rclpy.init(); n = Localizer()
    try: rclpy.spin(n)
    except KeyboardInterrupt: pass
    finally: n.destroy_node(); rclpy.shutdown()

if __name__ == "__main__": main()
