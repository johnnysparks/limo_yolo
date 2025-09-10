#!/usr/bin/env python3
import time
from typing import Optional

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose
from vision_msgs.msg import BoundingBox2D
from cv_bridge import CvBridge

# ultralytics >= 8.x
try:
    from ultralytics import YOLO
except ImportError:
    YOLO = None


class LimoYoloNode(Node):
    def __init__(self):
        super().__init__("limo_yolo")

        # ---- Parameters
        self.declare_parameter("image_topic", "/limo/depth_camera_link/image_raw")
        self.declare_parameter("model", "yolov8n.pt")  # COCO (includes 'dog')
        self.declare_parameter("score_thresh", 0.35)
        self.declare_parameter("filter_class", "dog")     # e.g., "dog" to keep only dogs
        self.declare_parameter("publish_annotated", True)
        self.declare_parameter("frame_skip", 1)  # process 1 of every (frame_skip+1) frames


        self.image_topic: str = self.get_parameter("image_topic").get_parameter_value().string_value
        self.model_path: str = self.get_parameter("model").get_parameter_value().string_value
        self.score_thresh: float = self.get_parameter("score_thresh").get_parameter_value().double_value
        self.filter_class: str = self.get_parameter("filter_class").get_parameter_value().string_value.strip().lower()
        self.publish_annotated: bool = self.get_parameter("publish_annotated").get_parameter_value().bool_value
        self.frame_skip = self.get_parameter("frame_skip").get_parameter_value().integer_value
        self._skip = 0

        # ---- QoS tuned for camera (sensor data)
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )

        # ---- IO
        self.bridge = CvBridge()
        self.sub = self.create_subscription(Image, self.image_topic, self.on_image, sensor_qos)
        self.pub_det = self.create_publisher(Detection2DArray, "detections", 10)
        self.pub_img: Optional[rclpy.publisher.Publisher] = None
        if self.publish_annotated:
            self.pub_img = self.create_publisher(Image, "image_annotated", 10)

        # ---- Load model lazily (so node starts even if model is big)
        self.model: Optional[YOLO] = None
        self.model_loaded = False
        self.model_names = {}
        self._load_model()

        self.get_logger().info(
            f"limo_yolo ready. Subscribing to {self.image_topic} | "
            f"model={self.model_path} | score>={self.score_thresh} | filter_class='{self.filter_class or 'ALL'}'"
        )

    def _load_model(self):
        if YOLO is None:
            self.get_logger().error("Ultralytics is not installed. Run: pip install ultralytics")
            raise RuntimeError("Ultralytics not installed")
        t0 = time.time()
        self.model = YOLO(self.model_path)
        self.model.fuse()  # small speedup on CPU
        self.model_names = self.model.names if hasattr(self.model, "names") else {}
        self.model_loaded = True
        self.get_logger().info(f"Loaded YOLO model '{self.model_path}' in {time.time()-t0:.2f}s")

    def on_image(self, msg: Image):
        if not self.model_loaded:
            return

        if self._skip < self.frame_skip:
            self._skip += 1
            return

        self._skip = 0

        # Convert ROS Image -> OpenCV (BGR)
        try:
            frame_bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding="bgr8")
        except Exception as e:
            self.get_logger().warn(f"cv_bridge conversion failed: {e}")
            return

        h, w = frame_bgr.shape[:2]

        # YOLO prefers RGB; convert (works either way, but this is explicit)
        frame_rgb = cv2.cvtColor(frame_bgr, cv2.COLOR_BGR2RGB)

        # Run inference (CPU by default)
        results = self.model.predict(
            frame_rgb,
            imgsz=320,  # modest size for CPU
            conf=self.score_thresh,
            verbose=False,
            device="cpu",
            max_det=10
        )

        det_array = Detection2DArray()
        det_array.header = msg.header

        if not results or len(results) == 0:
            self.pub_det.publish(det_array)
            if self.pub_img:
                self.pub_img.publish(self.bridge.cv2_to_imgmsg(frame_bgr, encoding="bgr8"))
            return

        r0 = results[0]
        annotated = frame_bgr.copy() if self.pub_img else None

        # Each box: xyxy, confidence, class id
        if r0.boxes is not None:
            boxes = r0.boxes
            xyxy = boxes.xyxy.cpu().numpy() if hasattr(boxes.xyxy, "cpu") else boxes.xyxy
            conf = boxes.conf.cpu().numpy() if hasattr(boxes.conf, "cpu") else boxes.conf
            cls  = boxes.cls.cpu().numpy() if hasattr(boxes.cls, "cpu") else boxes.cls

            for i in range(len(xyxy)):
                x1, y1, x2, y2 = xyxy[i]
                score = float(conf[i])
                cls_id = int(cls[i])
                cls_name = str(self.model_names.get(cls_id, str(cls_id))).lower()

                if self.filter_class and cls_name != self.filter_class:
                    continue

                # Bounding box center/size for vision_msgs
                cx = float((x1 + x2) / 2.0)
                cy = float((y1 + y2) / 2.0)
                sx = float(max(1.0, x2 - x1))
                sy = float(max(1.0, y2 - y1))

                det = Detection2D()
                det.header = msg.header

                det.bbox = BoundingBox2D()
                det.bbox.center.position.x = cx
                det.bbox.center.position.y = cy
                det.bbox.size_x = sx
                det.bbox.size_y = sy

                hyp = ObjectHypothesisWithPose()
                hyp.hypothesis.class_id = cls_name  # keep human-readable id
                hyp.hypothesis.score = score
                det.results.append(hyp)

                det_array.detections.append(det)

                # Draw on annotated image
                if annotated is not None:
                    p1 = (int(x1), int(y1))
                    p2 = (int(x2), int(y2))
                    cv2.rectangle(annotated, p1, p2, (0, 255, 0), 2)
                    label = f"{cls_name}:{score:.2f}"
                    cv2.putText(annotated, label, (p1[0], max(0, p1[1]-5)),
                                cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 1, cv2.LINE_AA)

        # Publish
        self.pub_det.publish(det_array)

        if self.pub_img and annotated is not None:
            try:
                out = self.bridge.cv2_to_imgmsg(annotated, encoding="bgr8")
                out.header = msg.header
                self.pub_img.publish(out)
            except Exception as e:
                self.get_logger().warn(f"Failed to publish annotated image: {e}")


def main():
    rclpy.init()
    node = LimoYoloNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
