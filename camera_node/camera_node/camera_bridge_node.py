#!/usr/bin/env python3
import base64
import time
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge


class CameraBridgeNode(Node):

    def __init__(self):
        super().__init__('camera_bridge_node')

        self.declare_parameter('jpeg_quality',  60)
        self.declare_parameter('publish_fps',   10.0)
        self.declare_parameter('resize_width',  640)
        self.declare_parameter('resize_height', 480)

        self._quality  = self.get_parameter('jpeg_quality').value
        self._min_dt   = 1.0 / self.get_parameter('publish_fps').value
        self._width    = self.get_parameter('resize_width').value
        self._height   = self.get_parameter('resize_height').value
        self._bridge   = CvBridge()
        self._last_pub = 0.0

        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=2,
        )

        self._pub = self.create_publisher(
            String, '/camera/image_compressed_b64', reliable_qos)

        self._sub = self.create_subscription(
            Image, '/camera/image_raw',
            self._on_image, sensor_qos)

        self.get_logger().info(
            f'camera_bridge_node started — '
            f'{self._width}x{self._height} @ '
            f'{1/self._min_dt:.0f} fps, '
            f'JPEG quality {self._quality}'
        )

    def _on_image(self, msg: Image) -> None:
        now = time.monotonic()
        if now - self._last_pub < self._min_dt:
            return
        self._last_pub = now

        try:
            frame = self._bridge.imgmsg_to_cv2(
                msg, desired_encoding='bgr8')

            if self._width > 0 and self._height > 0:
                frame = cv2.resize(
                    frame,
                    (self._width, self._height),
                    interpolation=cv2.INTER_LINEAR
                )

            ok, buf = cv2.imencode(
                '.jpg', frame,
                [cv2.IMWRITE_JPEG_QUALITY, self._quality]
            )
            if not ok:
                self.get_logger().warn('JPEG encode failed')
                return

            b64 = base64.b64encode(buf.tobytes()).decode('ascii')
            out = String()
            out.data = b64
            self._pub.publish(out)

        except Exception as exc:
            self.get_logger().error(f'camera_bridge error: {exc}')


def main(args=None):
    rclpy.init(args=args)
    node = CameraBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
