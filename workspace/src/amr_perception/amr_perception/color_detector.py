"""카메라 영상에서 지정 색상 물체를 찾아 방위각을 발행한다.

구독  camera/image_raw     sensor_msgs/Image       (센서 QoS)
      camera/camera_info   sensor_msgs/CameraInfo  (초점거리 fx, 주점 cx)
발행  color_target         amr_interfaces/ColorTarget   물체를 찾았을 때만
      color_detector/debug sensor_msgs/Image             검출 결과를 그린 영상
파라미터  color (red|green|blue), min_area_px, process_width
          process_width: 이 폭으로 줄여서 처리한다 (기본 480). TurtleBot3 waffle 카메라는 1920x1080 이라
                         원본 그대로 처리하면 느린 PC 에서 시뮬레이션 전체가 느려진다.
"""
import cv2
import rclpy
from amr_interfaces.msg import ColorTarget
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image

from amr_perception.color_blob import COLOR_RANGES, bearing_from_pixel, color_mask, largest_blob


class ColorDetector(Node):

    def __init__(self):
        super().__init__('color_detector')
        self.declare_parameter('color', 'red')
        self.declare_parameter('min_area_px', 80.0)
        self.declare_parameter('process_width', 480)
        color = self.get_parameter('color').value
        if color not in COLOR_RANGES:
            raise ValueError(f'color 는 {list(COLOR_RANGES)} 중 하나')
        self.bridge = CvBridge()
        self.fx = None
        self.cx = None
        self.found = False
        self.create_subscription(CameraInfo, 'camera/camera_info', self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, 'camera/image_raw', self.on_image, qos_profile_sensor_data)
        self.target_pub = self.create_publisher(ColorTarget, 'color_target', 10)
        self.debug_pub = self.create_publisher(Image, 'color_detector/debug', 10)
        self.get_logger().info(f'color_detector 시작: {color}')

    def on_info(self, msg: CameraInfo):
        # K = [fx 0 cx; 0 fy cy; 0 0 1]
        self.fx, self.cx = msg.k[0], msg.k[2]

    def on_image(self, msg: Image):
        if self.fx is None:
            self.get_logger().warn('camera_info 를 기다리는 중', throttle_duration_sec=5.0)
            return
        color = self.get_parameter('color').value
        bgr = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
        # 처리 해상도로 축소. 초점거리와 주점도 같은 비율로 바뀐다.
        scale = min(1.0, self.get_parameter('process_width').value / bgr.shape[1])
        if scale < 1.0:
            bgr = cv2.resize(bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        blob = largest_blob(color_mask(bgr, color), self.get_parameter('min_area_px').value)

        if blob is not None:
            u, v, area = blob
            target = ColorTarget()
            target.header = msg.header
            target.color = color
            target.bearing_rad = float(bearing_from_pixel(u, self.fx * scale, self.cx * scale))
            target.area_px = area
            target.cx, target.cy = int(u / scale), int(v / scale)   # 원본 영상 좌표로 되돌림
            self.target_pub.publish(target)
            cv2.circle(bgr, (u, v), 8, (0, 255, 255), 2)
            cv2.putText(bgr, f'{color} {target.bearing_rad * 57.2958:+.1f} deg', (10, 25),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.7, (0, 255, 255), 2)
        if (blob is not None) != self.found:
            self.found = blob is not None
            self.get_logger().info(f'{color} 물체 ' + ('발견' if self.found else '사라짐'))
        self.debug_pub.publish(self.bridge.cv2_to_imgmsg(bgr, encoding='bgr8', header=msg.header))


def main():
    rclpy.init()
    node = ColorDetector()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
