"""Synthetic ROS launch test: no physical camera, serial port or velocity publisher."""
import array
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import tempfile
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String
from aruco_msgs.msg import ArucoDetectionArray
import yaml


def main():
    if os.environ.get('ROS_DOMAIN_ID', '0') == '0':
        raise SystemExit('Set an unused ROS_DOMAIN_ID, e.g. ROS_DOMAIN_ID=212; never run in the robot domain.')
    source = Path(__file__).resolve().parents[1]/'src/truss_alignment/config/truss_alignment.yaml'
    c = yaml.safe_load(source.read_text())
    c['camera']['enabled'] = False
    c['dds_profile'] = None
    c['frames'] = {'body': 'test_body', 'camera': 'test_camera_optical'}
    c['topics'] = {key: '/portable_test/'+key for key in c['topics']}
    c['topics']['navigation_status'] = ''
    c['marker_xyzrpy'] = {2: None}
    c['marker_sizes'] = {2: .033}
    c['detector']['publish_debug_image'] = False
    rclpy.init()
    probe = Node('portable_truss_probe')
    states, targets, detections = [], [], []
    probe.create_subscription(String, c['topics']['status'], lambda m: states.append(json.loads(m.data)), 10)
    probe.create_subscription(PoseStamped, c['topics']['target_pose'], targets.append, 10)
    probe.create_subscription(ArucoDetectionArray, c['topics']['detections'], detections.append, 10)
    images = probe.create_publisher(Image, c['topics']['image'], qos_profile_sensor_data)
    infos = probe.create_publisher(CameraInfo, c['topics']['camera_info'], qos_profile_sensor_data)
    dictionary = cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    draw = getattr(cv2.aruco, 'generateImageMarker', None) or cv2.aruco.drawMarker
    canvas = np.full((480, 640), 255, dtype=np.uint8)
    canvas[160:288, 240:368] = draw(dictionary, 2, 128)

    def spin(seconds):
        until = time.monotonic()+seconds
        while time.monotonic() < until:
            rclpy.spin_once(probe, timeout_sec=.02)

    def send(wrong_calibration=False):
        info = CameraInfo()
        info.header.stamp = probe.get_clock().now().to_msg()
        info.header.frame_id = c['frames']['camera']
        info.width, info.height = (641 if wrong_calibration else 640), 480
        info.distortion_model = 'plumb_bob'
        info.k = [600., 0., 320., 0., 600., 240., 0., 0., 1.]
        info.d = [0.]*5
        image = Image()
        image.header = info.header
        image.width, image.height, image.step = 640, 480, 640
        image.encoding = 'mono8'
        image.data = array.array('B', canvas.tobytes())
        infos.publish(info)
        spin(.03)
        images.publish(image)
        spin(.10)

    try:
        with tempfile.TemporaryDirectory(prefix='truss ros moved ') as temp:
            config = Path(temp)/'config.yaml'
            for calibrated in (False, True):
                if calibrated:
                    c['front_extent'] = .29
                    c['body_from_camera_xyzrpy'] = [.17, .08, .6, -math.pi/2, 0., -math.pi/2]
                    c['marker_xyzrpy'] = {2: [0., .3, .5, math.pi/2, 0., math.pi/2]}
                config.write_text(yaml.safe_dump(c))
                with (Path(temp)/'launch.log').open('w+') as log:
                    p = subprocess.Popen(['ros2', 'launch', 'truss_alignment', 'preview.launch.py',
                                          'config:='+str(config)], stdout=log, stderr=subprocess.STDOUT)
                    try:
                        deadline = time.monotonic()+25
                        while time.monotonic() < deadline and images.get_subscription_count() == 0:
                            if p.poll() is not None:
                                raise RuntimeError('launch exited')
                            spin(.1)
                        assert images.get_subscription_count() > 0, 'no external image subscriber'
                        spin(.5)
                        states.clear(); detections.clear(); targets.clear()
                        for _ in range(15): send()
                        seen = [d for msg in detections for d in msg.detections if d.id == 2]
                        assert seen and any(d.pose_valid for d in seen), 'marker pose not detected'
                        assert all(abs(d.marker_size-.033)<1e-6 for d in seen), 'per-ID size was ignored'
                        if calibrated:
                            assert targets and targets[-1].header.frame_id == 'test_body'
                            assert any(s['state']=='TARGET_COMPUTED' for s in states)
                            before = len(targets)
                            for _ in range(6): send(wrong_calibration=True)
                            assert len(targets) == before, 'mismatched CameraInfo generated a target'
                            assert states[-1]['state'] == 'NO_TARGET_POSE'
                        else:
                            assert not targets
                            assert any(s['state']=='WAIT_GEOMETRY' for s in states)
                        spin(.7)
                        assert states[-1]['state'] == 'WAIT_FRESH_MARKERS'
                        assert not any(name == 'truss_camera' for name, _ in probe.get_node_names_and_namespaces())
                        for topic in ('/cmd_vel', '/wheeled_nav/cmd_vel_raw', '/wheeled_nav/cmd_vel'):
                            assert probe.count_publishers(topic) == 0
                        print(json.dumps({'calibrated': calibrated, 'marker_observations': len(seen),
                                          'targets': len(targets), 'last_state': states[-1]['state']}), flush=True)
                    except Exception:
                        log.flush(); log.seek(0); print(log.read())
                        raise
                    finally:
                        if p.poll() is None:
                            p.send_signal(signal.SIGINT)
                            try: p.wait(timeout=10)
                            except subprocess.TimeoutExpired:
                                p.terminate(); p.wait(timeout=5)
                        spin(.5)
        print('PASS: installed launch, external images, custom topics/frames, per-ID size, geometry and stale input.')
    finally:
        probe.destroy_node()
        if rclpy.ok(): rclpy.shutdown()


if __name__ == '__main__':
    main()
