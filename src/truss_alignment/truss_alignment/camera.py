"""Publish calibrated native UVC images; all deployment settings come from YAML."""
import array
import cv2
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image, CameraInfo
from .config import load_config, load_intrinsics


class Camera(Node):
    def __init__(self):
        super().__init__('truss_camera')
        config = load_config(self.declare_parameter('config_path', '').value)
        camera = config['camera']
        self.calibration = load_intrinsics(camera['calibration_file'])
        self.frame = config['frames']['camera']
        self.capture = cv2.VideoCapture(camera['device'], cv2.CAP_V4L2)
        if not self.capture.isOpened():
            raise RuntimeError('cannot open camera: '+camera['device'])
        self.capture.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*camera['fourcc']))
        self.capture.set(cv2.CAP_PROP_FRAME_WIDTH, self.calibration['image_width'])
        self.capture.set(cv2.CAP_PROP_FRAME_HEIGHT, self.calibration['image_height'])
        self.capture.set(cv2.CAP_PROP_FPS, camera['fps'])
        self.capture.set(cv2.CAP_PROP_BUFFERSIZE, 1)
        self.images = self.create_publisher(Image, config['topics']['image'], qos_profile_sensor_data)
        self.infos = self.create_publisher(CameraInfo, config['topics']['camera_info'], qos_profile_sensor_data)
        self.timer = self.create_timer(1/camera['fps'], self.tick)

    def tick(self):
        ok, frame = self.capture.read()
        c = self.calibration
        if not ok or frame.shape != (c['image_height'], c['image_width'], 3):
            self.get_logger().error('Camera frame unavailable or calibration resolution mismatch')
            return
        info = CameraInfo()
        info.header.stamp = self.get_clock().now().to_msg()
        info.header.frame_id = self.frame
        info.height, info.width = frame.shape[:2]
        info.distortion_model = c['distortion_model']
        for attribute, key in (('k', 'camera_matrix'), ('d', 'distortion_coefficients'),
                               ('r', 'rectification_matrix'), ('p', 'projection_matrix')):
            setattr(info, attribute, list(map(float, c[key]['data'])))
        image = Image()
        image.header = info.header
        image.height, image.width = frame.shape[:2]
        image.encoding = 'bgr8'
        image.step = image.width*3
        image.data = array.array('B', frame.tobytes())
        self.infos.publish(info)
        self.images.publish(image)


def main():
    rclpy.init()
    node = None
    try:
        node = Camera()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.capture.release()
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
