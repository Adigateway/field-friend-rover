import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
import cv2

class CameraPublisher(Node):
    def __init__(self):
        super().__init__('camera_publisher')

        self.declare_parameter('device', 0)
        self.declare_parameter('fps', 15)

        device = self.get_parameter('device').value
        fps = self.get_parameter('fps').value

        self.cap = cv2.VideoCapture(device)
        if not self.cap.isOpened():
            self.get_logger().error("Cannot open camera")
            raise RuntimeError("Camera not found")

        self.publisher = self.create_publisher(
            Image,
            '/camera/image_raw',
            10
        )

        self.bridge = CvBridge()
        self.timer = self.create_timer(
            1.0 / fps,
            self.publish_frame
        )

        self.get_logger().info("Camera node started")

    def publish_frame(self):
        ret, frame = self.cap.read()
        if not ret:
            self.get_logger().warn("Failed to grab frame")
            return

        msg = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        self.publisher.publish(msg)

    def destroy_node(self):
        self.cap.release()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CameraPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
