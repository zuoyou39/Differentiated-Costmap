import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO
import numpy as np
import time

from semantic_obstacle_msgs.msg import YoloInstance, YoloInstanceArray


_PALETTE = np.array([
    [0, 0, 0],
    [0, 0, 255],
    [0, 255, 0],
    [255, 0, 0],
    [0, 255, 255],
    [255, 0, 255],
    [255, 255, 0],
    [255, 128, 0],
    [128, 0, 255],
    [0, 128, 255],
    [128, 255, 0],
    [255, 0, 128],
], dtype=np.uint8)


class YoloSegPublisher(Node):
    def __init__(self):
        super().__init__('yolo_seg_node')
        self.declare_parameter('image_topic', '/image_raw')
        self.declare_parameter(
            'model_path',
            '/home/zuoyou39/ws_yolo_lidar_fusion/src/yolo_seg_node/models/yolov8n-seg.pt')
        self.declare_parameter('conf_thresh', 0.5)
        self.declare_parameter('max_instances', 254)
        self.declare_parameter('min_infer_period_sec', 0.40)
        self.declare_parameter('use_publish_stamp', True)

        img_topic = self.get_parameter('image_topic').get_parameter_value().string_value
        model_path = self.get_parameter('model_path').get_parameter_value().string_value
        self.conf = self.get_parameter('conf_thresh').get_parameter_value().double_value
        self.max_instances = self.get_parameter('max_instances').get_parameter_value().integer_value
        self.min_infer_period = self.get_parameter(
            'min_infer_period_sec').get_parameter_value().double_value
        self.use_publish_stamp = self.get_parameter(
            'use_publish_stamp').get_parameter_value().bool_value

        self.bridge = CvBridge()
        self.model = YOLO(model_path)
        self._busy = False
        self._last_infer_wall = 0.0
        self._pending_msg = None

        self.img_sub = self.create_subscription(Image, img_topic, self.img_callback, 1)
        self.seg_mask_pub = self.create_publisher(Image, '/yolo/seg_mask', 10)
        self.seg_mask_viz_pub = self.create_publisher(Image, '/yolo/seg_mask_viz', 10)
        self.seg_overlay_pub = self.create_publisher(Image, '/yolo/seg_overlay', 10)
        self.instance_info_pub = self.create_publisher(
            YoloInstanceArray, '/yolo/instance_info', 10)
        self.get_logger().info(
            'YOLOv8-seg ready: publish_stamp=%s min_period=%.2fs model=%s' %
            (self.use_publish_stamp, self.min_infer_period, model_path))

    def _stamp_now(self, header, src_header):
        header.frame_id = src_header.frame_id
        if self.use_publish_stamp:
            header.stamp = self.get_clock().now().to_msg()
        else:
            header.stamp = src_header.stamp

    def _colorize(self, id_mask):
        h, w = id_mask.shape
        viz = np.zeros((h, w, 3), dtype=np.uint8)
        max_id = int(id_mask.max()) if id_mask.size else 0
        for i in range(1, max_id + 1):
            color = _PALETTE[i % len(_PALETTE)]
            if i % len(_PALETTE) == 0:
                color = _PALETTE[1]
            viz[id_mask == i] = color
        return viz

    def img_callback(self, msg):
        now = time.monotonic()
        if self._busy:
            self._pending_msg = msg
            return
        if (now - self._last_infer_wall) < self.min_infer_period:
            self._pending_msg = msg
            return
        self._run_infer(msg)

    def _run_infer(self, msg):
        self._busy = True
        self._last_infer_wall = time.monotonic()
        try:
            cv_img = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            results = self.model(cv_img, conf=self.conf, task='segment', verbose=False)
            res = results[0]
            h, w = cv_img.shape[:2]
            id_mask = np.zeros((h, w), dtype=np.uint8)
            arr = YoloInstanceArray()

            if res.masks is not None and res.boxes is not None:
                n = min(len(res.boxes), int(self.max_instances))
                for inst_idx in range(n):
                    box = res.boxes[inst_idx]
                    cls_id = int(box.cls.item()) if hasattr(box.cls, 'item') else int(box.cls[0].cpu())
                    conf = float(box.conf.item()) if hasattr(box.conf, 'item') else float(box.conf[0].cpu())
                    xyxy = box.xyxy[0].cpu().numpy()
                    inst = YoloInstance()
                    inst.cx = float((xyxy[0] + xyxy[2]) * 0.5)
                    inst.cy = float((xyxy[1] + xyxy[3]) * 0.5)
                    inst.class_id = cls_id
                    inst.conf = conf
                    inst.x1 = float(xyxy[0]); inst.y1 = float(xyxy[1])
                    inst.x2 = float(xyxy[2]); inst.y2 = float(xyxy[3])
                    arr.instances.append(inst)
                    m = res.masks.data[inst_idx].cpu().numpy()
                    if m.ndim > 2:
                        m = np.squeeze(m)
                    m = cv2.resize(m, (w, h), interpolation=cv2.INTER_NEAREST)
                    id_mask[m > 0.5] = np.uint8(inst_idx + 1)

            # Same publish-time stamp on mask + instances for fusion ApproximateTime
            stamp = self.get_clock().now().to_msg() if self.use_publish_stamp else msg.header.stamp
            frame_id = msg.header.frame_id

            mask_msg = self.bridge.cv2_to_imgmsg(id_mask, encoding='mono8')
            mask_msg.header.stamp = stamp
            mask_msg.header.frame_id = frame_id
            arr.header.stamp = stamp
            arr.header.frame_id = frame_id
            self.seg_mask_pub.publish(mask_msg)
            self.instance_info_pub.publish(arr)

            viz = self._colorize(id_mask)
            viz_msg = self.bridge.cv2_to_imgmsg(viz, encoding='bgr8')
            viz_msg.header.stamp = stamp
            viz_msg.header.frame_id = frame_id
            self.seg_mask_viz_pub.publish(viz_msg)

            # both uint8 — avoid OpenCV arithm type error
            if np.any(id_mask):
                overlay = cv2.addWeighted(cv_img, 0.55, viz, 0.45, 0)
            else:
                overlay = cv_img
            ov_msg = self.bridge.cv2_to_imgmsg(overlay, encoding='bgr8')
            ov_msg.header.stamp = stamp
            ov_msg.header.frame_id = frame_id
            self.seg_overlay_pub.publish(ov_msg)
        except Exception as ex:
            self.get_logger().error('YOLO infer failed: %s' % ex)
        finally:
            self._busy = False
            if self._pending_msg is not None:
                pending = self._pending_msg
                self._pending_msg = None
                if (time.monotonic() - self._last_infer_wall) >= self.min_infer_period:
                    self._run_infer(pending)


def main(args=None):
    rclpy.init(args=args)
    node = YoloSegPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.destroy_node()
        except Exception:
            pass
        try:
            if rclpy.ok():
                rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
