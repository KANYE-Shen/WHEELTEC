#!/usr/bin/env python3
"""Bridge RDK X5 TROS BPU person detections + Astra depth into /perception/person_boxes."""
import json
import math
import time
import numpy as np

PERSON_TYPES = {'body', 'person'}


def targets_to_boxes(targets, depth_mm, rgb_size=(640, 480), min_score=0.45, pad_px=6):
    """Convert TROS ai_msgs PerceptionTargets + aligned depth image (mm) to DynamicMaskNode boxes."""
    if depth_mm is None or depth_mm.ndim != 2 or depth_mm.size == 0:
        return []
    dh, dw = depth_mm.shape
    rw, rh = rgb_size
    if rw <= 0 or rh <= 0:
        return []
    sx, sy = dw / float(rw), dh / float(rh)
    boxes = []
    for target in targets:
        rois = getattr(target, 'rois', None) or []
        for roi in rois:
            kind = str(getattr(roi, 'type', '')).lower()
            score = float(getattr(roi, 'confidence', 0.0))
            if kind not in PERSON_TYPES or score < min_score:
                continue
            rect = roi.rect
            x1 = int(math.floor(rect.x_offset * sx))
            y1 = int(math.floor(rect.y_offset * sy))
            x2 = int(math.ceil((rect.x_offset + rect.width) * sx))
            y2 = int(math.ceil((rect.y_offset + rect.height) * sy))
            if x2 <= 0 or y2 <= 0 or x1 >= dw or y1 >= dh:
                continue
            cx1, cx2 = max(0, x1), min(dw, x2)
            cy1, cy2 = max(0, y1), min(dh, y2)
            if cx2 <= cx1 or cy2 <= cy1:
                continue
            mx = (cx2 - cx1) // 4
            my = (cy2 - cy1) // 4
            ix1, ix2 = cx1 + mx, max(cx1 + mx + 1, cx2 - mx)
            iy1, iy2 = cy1 + my, max(cy1 + my + 1, cy2 - my)
            core = depth_mm[iy1:iy2, ix1:ix2]
            valid = core[(core >= 550) & (core <= 4500)]
            if valid.size == 0:
                continue
            depth_m = round(float(np.median(valid)) / 1000.0, 4)
            u1 = max(0, x1 - pad_px)
            v1 = max(0, y1 - pad_px)
            u2 = min(dw - 1, x2 - 1 + pad_px)
            v2 = min(dh - 1, y2 - 1 + pad_px)
            if u2 > u1 and v2 > v1:
                boxes.append({
                    'u1': int(u1), 'v1': int(v1), 'u2': int(u2), 'v2': int(v2),
                    'score': round(score, 4), 'depth_m': depth_m,
                })
    return boxes


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import String

    try:
        from ai_msgs.msg import PerceptionTargets
    except ImportError:
        PerceptionTargets = None

    class BpuPersonBridge(Node):
        def __init__(self):
            super().__init__('bpu_person_bridge')
            self.depth_mm = None
            self.rgb_size = (
                int(self.declare_parameter('rgb_width', 640).value),
                int(self.declare_parameter('rgb_height', 480).value),
            )
            self.min_score = float(self.declare_parameter('min_score', 0.45).value)
            self.pad_px = int(self.declare_parameter('pad_px', 6).value)
            bpu_topic = str(self.declare_parameter('bpu_topic', '/hobot_mono2d_body_detection').value)
            self.last_jpeg = 0.0
            self.pub = self.create_publisher(String, '/perception/person_boxes', 10)
            self.jpeg_pub = self.create_publisher(CompressedImage, '/image_jpeg', 5)
            self.create_subscription(Image, '/camera/depth/image_raw', self.on_depth, qos_profile_sensor_data)
            self.create_subscription(
                CompressedImage, '/camera/color/image_raw/compressed',
                self.on_compressed, qos_profile_sensor_data,
            )
            if PerceptionTargets is None:
                self.get_logger().warn('ai_msgs not installed; BPU person bridge running in standby mode')
            else:
                self.create_subscription(PerceptionTargets, bpu_topic, self.on_targets, qos_profile_sensor_data)
                self.get_logger().info(f'BPU person bridge listening on {bpu_topic}')

        def on_depth(self, msg):
            if msg.encoding not in ('16UC1', 'mono16'):
                return
            arr = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width]
            self.depth_mm = arr

        def on_compressed(self, msg):
            now = time.monotonic()
            if now - self.last_jpeg < 0.1 or not msg.data:
                return
            self.last_jpeg = now
            out = CompressedImage()
            out.header = msg.header
            out.format = 'jpeg'
            out.data = msg.data
            self.jpeg_pub.publish(out)

        def on_targets(self, msg):
            boxes = targets_to_boxes(msg.targets, self.depth_mm, self.rgb_size, self.min_score, self.pad_px)
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            payload = json.dumps({
                'stamp': stamp,
                'frame_id': 'camera_depth_optical_frame',
                'boxes': boxes,
            }, separators=(',', ':'))
            self.pub.publish(String(data=payload))

    rclpy.init()
    node = BpuPersonBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
