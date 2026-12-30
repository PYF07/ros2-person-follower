"""Find people in the camera image and publish their boxes."""

import os

from ament_index_python.packages import get_package_share_directory
import cv2
from cv_bridge import CvBridge
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image
from std_msgs.msg import String
from vision_msgs.msg import Detection2D, Detection2DArray, ObjectHypothesisWithPose

from person_follower.yolox import PersonDetector

GREEN = (60, 200, 60)
WHITE = (255, 255, 255)


class DetectorNode(Node):
    """Run the person detector on every camera image."""

    def __init__(self):
        super().__init__('detector_node')
        default_model = os.path.join(
            get_package_share_directory('person_follower'), 'weights', 'yolox_nano.onnx')
        self.declare_parameter('model', default_model)
        self.declare_parameter('score_threshold', 0.4)
        self.declare_parameter('nms_threshold', 0.45)

        self.detector = PersonDetector(
            self.get_parameter('model').value,
            self.get_parameter('score_threshold').value,
            self.get_parameter('nms_threshold').value)
        self.bridge = CvBridge()
        self.status = 'Follower not started'

        self.detection_pub = self.create_publisher(Detection2DArray, 'person_detections', 10)
        # Keep only the newest image, so a slow computer never works on old ones.
        newest = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        self.image_pub = self.create_publisher(Image, 'person_image', newest)
        self.create_subscription(String, 'follower_status', self.on_status, 10)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, newest)
        self.get_logger().info('Detector ready.')

    def on_status(self, message):
        """Remember the follower status, it is drawn on the image."""
        self.status = message.data

    def on_image(self, message):
        """Detect people in one image."""
        image = self.bridge.imgmsg_to_cv2(message, 'bgr8').copy()
        people = self.detector.detect(image)

        array = Detection2DArray()
        array.header = message.header
        for person in people:
            array.detections.append(self.to_message(person, message.header))
        self.detection_pub.publish(array)

        self.draw(image, people)
        output = self.bridge.cv2_to_imgmsg(image, 'bgr8')
        output.header = message.header
        self.image_pub.publish(output)

    @staticmethod
    def to_message(person, header):
        """Convert one detection to a ROS message."""
        score, x, y, width, height = person
        detection = Detection2D()
        detection.header = header
        detection.bbox.center.position.x = x
        detection.bbox.center.position.y = y
        detection.bbox.size_x = width
        detection.bbox.size_y = height
        result = ObjectHypothesisWithPose()
        result.hypothesis.class_id = 'person'
        result.hypothesis.score = score
        detection.results.append(result)
        return detection

    def draw(self, image, people):
        """Draw the boxes and the follower status."""
        for score, x, y, width, height in people:
            left, top = int(x - width / 2), int(y - height / 2)
            right, bottom = int(x + width / 2), int(y + height / 2)
            cv2.rectangle(image, (left, top), (right, bottom), GREEN, 2)
            cv2.putText(image, f'person {score:.2f}', (left, max(top - 6, 36)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, GREEN, 1, cv2.LINE_AA)
        cv2.rectangle(image, (0, 0), (image.shape[1], 24), (40, 40, 40), -1)
        cv2.putText(image, self.status, (8, 17),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.45, WHITE, 1, cv2.LINE_AA)


def main(args=None):
    rclpy.init(args=args)
    node = DetectorNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
