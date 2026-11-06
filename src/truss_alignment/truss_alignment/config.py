"""Load one portable YAML and reject invalid geometry before ROS startup."""
import argparse
import math
from pathlib import Path
import re

import numpy as np
import yaml


def fields(value, expected, label):
    if not isinstance(value, dict) or set(value) != set(expected.split()):
        raise ValueError('{} must contain exactly: {}'.format(label, expected))


def positive(value, label):
    if (isinstance(value, bool) or not isinstance(value, (int, float)) or
            not math.isfinite(value) or value <= 0):
        raise ValueError(label+' must be a finite positive number')


def pose(value, label):
    if value is not None and (not isinstance(value, list) or len(value) != 6 or any(
            isinstance(v, bool) or not isinstance(v, (int, float)) or not math.isfinite(v)
            for v in value)):
        raise ValueError(label+' must be null or [x,y,z,roll,pitch,yaw] with six finite numbers')


def marker_map(value, label):
    if not isinstance(value, dict):
        raise ValueError(label+' must be a mapping keyed by nonnegative integer IDs')
    result = {}
    for key, item in value.items():
        if (isinstance(key, bool) or not isinstance(key, (str, int)) or
                not str(key).isdigit() or int(key) in result):
            raise ValueError(label+' contains an invalid or duplicate ID')
        result[int(key)] = item
    return result


def load_intrinsics(path):
    c = yaml.safe_load(Path(path).read_text())
    if not isinstance(c, dict):
        raise ValueError('camera calibration must be a ROS CameraInfo YAML mapping')
    for key in ('image_width', 'image_height'):
        if type(c.get(key)) is not int or c[key] <= 0:
            raise ValueError(key+' must be a positive integer')
    if c.get('distortion_model') not in ('plumb_bob', 'rational_polynomial'):
        raise ValueError('camera distortion model must be plumb_bob or rational_polynomial')
    sizes = {'camera_matrix': (3, 3), 'rectification_matrix': (3, 3),
             'projection_matrix': (3, 4)}
    for key, shape in sizes.items():
        item = c.get(key, {})
        data = np.asarray(item.get('data', []), dtype=float)
        if ((item.get('rows'), item.get('cols')) != shape or
                data.shape != (shape[0]*shape[1],) or not np.isfinite(data).all()):
            raise ValueError('invalid '+key)
    k = np.asarray(c['camera_matrix']['data']).reshape(3, 3)
    if k[0, 0] <= 0 or k[1, 1] <= 0 or not np.allclose(k[2], [0, 0, 1]):
        raise ValueError('camera_matrix must have positive focal lengths and bottom row [0,0,1]')
    item = c.get('distortion_coefficients', {})
    d = np.asarray(item.get('data', []), dtype=float)
    allowed = (4, 5) if c['distortion_model'] == 'plumb_bob' else (8, 12, 14)
    if (d.ndim != 1 or len(d) not in allowed or not np.isfinite(d).all() or
            item.get('rows') != 1 or item.get('cols') != len(d)):
        raise ValueError('invalid distortion_coefficients')
    return c


def load_config(path):
    path = Path(path).expanduser().resolve()
    c = yaml.safe_load(path.read_text())
    fields(c, 'dictionary marker_size marker_sizes marker_xyzrpy front_extent '
           'body_from_camera_xyzrpy clearance max_reprojection_error observation_timeout '
           'translation_agreement rotation_agreement_deg status_period use_sim_time '
           'camera frames topics detector dds_profile', 'config')
    if not isinstance(c['dictionary'], str) or not re.fullmatch(r'DICT_[A-Z0-9_]+', c['dictionary']):
        raise ValueError('dictionary must use its full OpenCV DICT_ name')
    for key in ('marker_size', 'clearance', 'max_reprojection_error', 'observation_timeout',
                'translation_agreement', 'rotation_agreement_deg', 'status_period'):
        positive(c[key], key)
    if c['rotation_agreement_deg'] > 180:
        raise ValueError('rotation_agreement_deg must be at most 180')
    if c['front_extent'] is not None:
        positive(c['front_extent'], 'front_extent')
    pose(c['body_from_camera_xyzrpy'], 'body_from_camera_xyzrpy')
    c['marker_xyzrpy'] = marker_map(c['marker_xyzrpy'], 'marker_xyzrpy')
    c['marker_sizes'] = marker_map(c['marker_sizes'], 'marker_sizes')
    for key, value in c['marker_xyzrpy'].items():
        pose(value, 'marker_xyzrpy.'+str(key))
    for key, value in c['marker_sizes'].items():
        positive(value, 'marker_sizes.'+str(key))
        if key not in c['marker_xyzrpy']:
            raise ValueError('marker_sizes ID must also exist in marker_xyzrpy')
    fields(c['camera'], 'enabled device calibration_file fps fourcc', 'camera')
    fields(c['frames'], 'camera body', 'frames')
    fields(c['topics'], 'image camera_info detections marker_poses debug_image target_pose '
           'status navigation_status', 'topics')
    fields(c['detector'], 'corner_refinement publish_debug_image axis_length publish_tf tf_prefix', 'detector')
    for label, value in [('use_sim_time', c['use_sim_time']), ('camera.enabled', c['camera']['enabled'])]+[
            ('detector.'+k, c['detector'][k]) for k in ('corner_refinement', 'publish_debug_image', 'publish_tf')]:
        if type(value) is not bool:
            raise ValueError(label+' must be true or false')
    if c['use_sim_time'] and c['camera']['enabled']:
        raise ValueError('use_sim_time requires camera.enabled: false and externally stamped images')
    positive(c['camera']['fps'], 'camera.fps')
    positive(c['detector']['axis_length'], 'detector.axis_length')
    if not isinstance(c['camera']['device'], str) or not c['camera']['device']:
        raise ValueError('camera.device must be a device path')
    if not isinstance(c['camera']['fourcc'], str) or len(c['camera']['fourcc']) != 4:
        raise ValueError('camera.fourcc must contain four characters')
    for label, value in dict(c['frames'], tf_prefix=c['detector']['tf_prefix']).items():
        if not isinstance(value, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_/]*', value):
            raise ValueError(label+' is not a valid frame name/prefix')
    if c['frames']['body'] == c['frames']['camera']:
        raise ValueError('body and optical camera frames must be distinct')
    for key, value in c['topics'].items():
        if key == 'navigation_status' and value == '':
            continue
        if (not isinstance(value, str) or not re.fullmatch(r'/?[A-Za-z_][A-Za-z0-9_/]*', value)
                or '//' in value or value.endswith('/')):
            raise ValueError('invalid topic: '+key)
    topics = [v for v in c['topics'].values() if v]
    if len(topics) != len(set(topics)):
        raise ValueError('each topic must have a distinct name')
    for group, key in ((c['camera'], 'calibration_file'), (c, 'dds_profile')):
        value = group[key]
        if value is None and key == 'dds_profile':
            continue
        if not isinstance(value, str) or not value:
            raise ValueError(key+' must be a path')
        group[key] = str((path.parent/Path(value).expanduser()).resolve())
    if c['camera']['enabled']:
        load_intrinsics(c['camera']['calibration_file'])
    if c['dds_profile'] and not Path(c['dds_profile']).is_file():
        raise ValueError('DDS profile does not exist: '+c['dds_profile'])
    return c


def main():
    parser = argparse.ArgumentParser(description='Check portable truss configuration without ROS or a camera')
    parser.add_argument('config')
    args = parser.parse_args()
    c = load_config(args.config)
    missing = [k for k in ('front_extent', 'body_from_camera_xyzrpy') if c[k] is None]
    if not any(p is not None for p in c['marker_xyzrpy'].values()):
        missing.append('marker_xyzrpy')
    print('Configuration valid. '+('Pending calibration: '+', '.join(missing) if missing else 'Geometry complete.'))


if __name__ == '__main__':
    main()
