import copy
from pathlib import Path
import shutil
import tempfile
import unittest
import yaml
from truss_alignment.config import load_config, load_intrinsics
from truss_alignment.geometry import parking_pose


class ConfigTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory(prefix='truss moved workspace ')
        self.addCleanup(self.tmp.cleanup)
        self.folder = Path(self.tmp.name)/'新设备配置'
        source = Path(__file__).resolve().parents[1]/'src/truss_alignment/config'
        shutil.copytree(source, self.folder)
        self.path = self.folder/'truss_alignment.yaml'
        self.config = yaml.safe_load(self.path.read_text())

    def load(self, c):
        self.path.write_text(yaml.safe_dump(c))
        return load_config(self.path)

    def test_relocation_and_unmeasured_geometry(self):
        c = self.load(self.config)
        self.assertEqual(c['camera']['calibration_file'], str((self.folder/'camera.yaml').resolve()))
        self.assertIsNone(c['front_extent'])
        self.assertIsNone(c['body_from_camera_xyzrpy'])
        self.assertTrue(all(v is None for v in c['marker_xyzrpy'].values()))
        self.assertEqual(c['clearance'], .1)

    def test_external_camera_needs_no_local_device_or_intrinsic_file(self):
        self.config['camera']['enabled'] = False
        self.config['camera']['calibration_file'] = 'not_on_this_computer.yaml'
        self.config['use_sim_time'] = True
        self.config['dds_profile'] = None
        self.config['topics']['image'] = '/new_camera/rgb'
        self.config['topics']['navigation_status'] = ''
        c = self.load(self.config)
        self.assertEqual(c['topics']['image'], '/new_camera/rgb')

    def test_front_extent_and_clearance_change_parking_distance(self):
        self.config.update(front_extent=.42, clearance=.12)
        c = self.load(self.config)
        self.assertAlmostEqual(parking_pose(c['front_extent'], c['clearance'])[0, 3], .54)

    def test_custom_marker_size_and_string_id(self):
        self.config['marker_xyzrpy'] = {'23': [0, .2, .6, 0, 0, 1.57]}
        self.config['marker_sizes'] = {'23': .033}
        c = self.load(self.config)
        self.assertEqual(c['marker_sizes'], {23: .033})
        self.assertEqual(len(c['marker_xyzrpy'][23]), 6)

    def test_bad_lengths_poses_and_unknown_keys_rejected(self):
        for key, value in [('clearance', -.1), ('marker_size', float('nan')),
                           ('front_extent', True), ('observation_timeout', 0),
                           ('rotation_agreement_deg', 181), ('unknown_parameter', 4),
                           ('body_from_camera_xyzrpy', [0, 0, 0]),
                           ('marker_xyzrpy', {2: [0, 0, 0, 0, 0, float('inf')]}),
                           ('marker_sizes', {88: .02})]:
            with self.subTest(key=key):
                c = copy.deepcopy(self.config); c[key] = value
                with self.assertRaises(ValueError): self.load(c)

    def test_bad_nested_config_and_duplicate_ids_rejected(self):
        cases = [('camera', 'enabled', 'false'), ('camera', 'fps', 0),
                 ('topics', 'image', self.config['topics']['status']),
                 ('frames', 'body', self.config['frames']['camera']),
                 ('marker_xyzrpy', '2', None)]
        for section, key, value in cases:
            with self.subTest(section=section, key=key):
                c = copy.deepcopy(self.config); c[section][key] = value
                with self.assertRaises(ValueError): self.load(c)

    def test_wrong_camera_intrinsics_rejected(self):
        path = self.folder/'camera.yaml'
        original = yaml.safe_load(path.read_text())
        for key, value in [('image_width', 0), ('distortion_model', 'equidistant'),
                           ('camera_matrix', {'rows': 3, 'cols': 3, 'data': [0]*9})]:
            c = copy.deepcopy(original); c[key] = value
            path.write_text(yaml.safe_dump(c))
            with self.subTest(key=key), self.assertRaises(ValueError): load_intrinsics(path)


if __name__ == '__main__':
    unittest.main()
