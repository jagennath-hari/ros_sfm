#!/usr/bin/env python3
"""Run inside the final image: verify playback completion, interruption and errors."""
import json
import importlib.util
import importlib.machinery
import math
import os
from pathlib import Path
import signal
import shutil
import struct
import subprocess
import tempfile
import time
import unittest
import yaml
import uuid
import zlib
import numpy as np
import rclpy
from composition_interfaces.srv import ListNodes
from ament_index_python.packages import get_package_share_directory

import rosbag2_py
from nav_msgs.msg import Odometry
from rclpy.serialization import serialize_message
from sensor_msgs.msg import CameraInfo, Image


def write_bag(path, child_frame='optical'):
    writer = rosbag2_py.SequentialWriter()
    writer.open(rosbag2_py.StorageOptions(uri=str(path), storage_id='sqlite3'),
                rosbag2_py.ConverterOptions('', ''))
    for topic, type_name in [('rgb', 'sensor_msgs/msg/Image'),
                             ('depth', 'sensor_msgs/msg/Image'),
                             ('info', 'sensor_msgs/msg/CameraInfo'),
                             ('odom', 'nav_msgs/msg/Odometry')]:
        writer.create_topic(rosbag2_py.TopicMetadata(
            id=0, name=f'/system_test/{topic}', type=type_name, serialization_format='cdr'))
    for i in range(40):
        timestamp = 100_000_000_000 + i * 100_000_000
        info = CameraInfo()
        info.header.frame_id = 'optical'
        info.header.stamp.sec = timestamp // 1_000_000_000
        info.header.stamp.nanosec = timestamp % 1_000_000_000
        info.width = info.height = 2
        info.k = [100., 0., 0., 0., 100., 0., 0., 0., 1.]
        info.p = [100., 0., 0., 0., 0., 100., 0., 0., 0., 0., 1., 0.]
        rgb = Image()
        rgb.header = info.header
        rgb.width = rgb.height = 2
        rgb.encoding, rgb.step = 'bgr8', 6
        rgb.data = bytes([0, 0, 255] * 4)
        depth = Image()
        depth.header = info.header
        depth.width = depth.height = 2
        depth.encoding, depth.step = '32FC1', 8
        depth.data = struct.pack('<4f', 2., 2., 2., 2.)
        odom = Odometry()
        odom.header.stamp = info.header.stamp
        odom.header.frame_id, odom.child_frame_id = 'world', child_frame
        odom.pose.pose.position.x = 1.
        odom.pose.pose.orientation.w = 1.
        for topic, message in [('info', info), ('rgb', rgb), ('depth', depth), ('odom', odom)]:
            writer.write(f'/system_test/{topic}', serialize_message(message), timestamp)
    del writer


class SystemChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init(args=[])
        cls.temp = tempfile.TemporaryDirectory(prefix='sfm-system-check-')
        cls.root = Path(cls.temp.name)
        cls.bag = cls.root / 'bag'
        write_bag(cls.bag)
        cls.body_bag = cls.root / 'body-bag'
        write_bag(cls.body_bag, child_frame='body')
        cls.params = cls.root / 'params.yaml'
        cls.params.write_text('''structure_from_motion:
  ros__parameters:
    rgb_topic: /system_test/rgb
    depth_topic: /system_test/depth
    camera_topic: /system_test/info
    odom_topic: /system_test/odom
    pixel_stride: 1
    leaf_size: 0.001
''')

    @classmethod
    def tearDownClass(cls):
        cls.temp.cleanup()
        rclpy.shutdown()

    def command(self, name, rate='2.0', bag=None):
        return ['sfm-run', '--device', 'cpu', '--params', str(self.params),
                '--bag', str(bag or self.bag), '--rate', rate,
                '--output', str(self.root / name)]

    def check_export(self, name):
        output = self.root / name
        report = json.loads((output / 'run.json').read_text())
        self.assertGreater(report['processed_frames'], 0, report)
        self.assertTrue(report['intra_process_enabled'], report)
        self.assertEqual(report['map_points'], 4, report)
        self.assertGreater((output / 'map.pcd').stat().st_size, 100)
        self.assertEqual((output / 'map.pcd').stat().st_uid, os.getuid())
        self.assertTrue((output / 'trajectory.tum').read_text().strip())
        plots = output / 'plots'
        metrics = json.loads((plots / 'metrics.json').read_text())
        self.assertFalse(metrics['accuracy']['available'])
        self.assertFalse(metrics['accuracy']['dense_map_accuracy_available'])
        self.assertFalse(metrics['sensor_agreement']['independent_ground_truth'])
        self.assertFalse(metrics['sensor_agreement']['held_out'])
        self.assertGreater(metrics['progress_events_received'], 0)
        self.assertEqual(metrics['run']['map_points'], report['map_points'])
        for name in ('trajectory', 'checkpoint_errors', 'run_summary', 'processing_progress', 'depth_agreement', 'surface_agreement'):
            self.assertTrue((plots / (name + '.png')).read_bytes().startswith(b'\x89PNG'))
            self.assertTrue((plots / (name + '.pdf')).read_bytes().startswith(b'%PDF'))

    def test_bag_finishes_and_exports(self):
        result = subprocess.run(self.command('completed'), text=True, capture_output=True, timeout=45)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.check_export('completed')

    def test_interrupt_stops_playback_and_exports(self):
        log = self.root / 'interrupted.log'
        with log.open('w') as stream:
            process = subprocess.Popen(self.command('interrupted', rate='0.5'),
                                       stdout=stream, stderr=subprocess.STDOUT)
            try:
                deadline = time.monotonic() + 20
                while 'Mapper ready' not in log.read_text():
                    self.assertIsNone(process.poll(), log.read_text())
                    self.assertLess(time.monotonic(), deadline, log.read_text())
                    time.sleep(0.1)
                time.sleep(2)
                process.send_signal(signal.SIGINT)
                self.assertEqual(process.wait(timeout=30), 0, log.read_text())
            finally:
                if process.poll() is None:
                    process.kill()
                    process.wait()
        self.check_export('interrupted')

    def test_profile_publishes_extrinsics_and_routes_namespaced_export_service(self):
        profile_file = Path(get_package_share_directory('sfm_bringup'), 'profiles', 'synthetic_rgbd.yaml')
        profile = yaml.safe_load(profile_file.read_text())
        profile['namespace'] = '/profile_test'
        profile['topics']['tf'] = '/profile_tf/tf'
        profile['topics']['tf_static'] = '/profile_tf/tf_static'
        profile['outputs'] = {'cloud': '/profile_mapped/cloud',
                              'save_map': '/profile_mapped/save'}
        path = self.root / 'custom-profile.yaml'
        path.write_text(yaml.safe_dump(profile))
        result = subprocess.run(self.command('profiled', bag=self.body_bag) + ['--profile', str(path)],
                                text=True, capture_output=True, timeout=45)
        self.assertEqual(result.returncode, 0, result.stdout + result.stderr)
        self.check_export('profiled')
        contents = (self.root / 'profiled' / 'map.pcd').read_bytes()
        header, data = contents.split(b'DATA binary\n', 1)
        sizes = next(line for line in header.splitlines() if line.startswith(b'SIZE ')).split()[1:]
        stride = sum(int(size) for size in sizes)
        xs = [struct.unpack_from('<f', data, offset)[0] for offset in range(0, len(data), stride)]
        self.assertAlmostEqual(min(xs), 1.25, places=5)
        self.assertAlmostEqual(max(xs), 1.27, places=5)

    def test_ros_launch_entrypoints_load_composable_nodes(self):
        for package, launch_file, expected in [
                ('sfm', 'semantic_sfm.launch.py', {'/structure_from_motion'}),
                ('sfm_bringup', 'mapping.launch.py', {'/sfm_frames', '/structure_from_motion'})]:
            name = f'launch_check_{uuid.uuid4().hex[:8]}'
            observer = rclpy.create_node(f'observer_{name}')
            log = self.root / f'{name}.log'
            with log.open('w') as stream:
                process = subprocess.Popen(['ros2', 'launch', package, launch_file,
                                            f'container_name:={name}'],
                                           stdout=stream, stderr=subprocess.STDOUT,
                                           start_new_session=True)
                try:
                    client = observer.create_client(ListNodes, f'/{name}/_container/list_nodes')
                    deadline = time.monotonic() + 20
                    seen = set()
                    while seen != expected:
                        self.assertIsNone(process.poll(), log.read_text())
                        self.assertLess(time.monotonic(), deadline, log.read_text())
                        if client.wait_for_service(timeout_sec=0.1):
                            future = client.call_async(ListNodes.Request())
                            rclpy.spin_until_future_complete(observer, future, timeout_sec=2)
                            if future.done():
                                seen = set(future.result().full_node_names)
                    os.killpg(process.pid, signal.SIGINT)
                    self.assertEqual(process.wait(timeout=20), 0, log.read_text())
                finally:
                    if process.poll() is None:
                        os.killpg(process.pid, signal.SIGKILL)
                        process.wait()
                    observer.destroy_node()

    def test_bad_component_profile_fails_before_playback(self):
        path = self.root / 'bad-component.yaml'
        path.write_text(yaml.safe_dump({'schema_version': 1, 'adapters': [
            {'package': 'missing_sfm_adapter', 'plugin': 'missing::Adapter', 'name': 'missing'}]}))
        result = subprocess.run(self.command('bad-component') + ['--profile', str(path)],
                                text=True, capture_output=True, timeout=45)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('Cannot load missing::Adapter', result.stderr)
        self.assertFalse((self.root / 'bad-component').exists())

    def test_bad_bag_propagates_failure(self):
        bad = self.root / 'bad-bag'
        bad.mkdir()
        result = subprocess.run(self.command('failed', bag=bad), text=True,
                                capture_output=True, timeout=45)
        self.assertNotEqual(result.returncode, 0)
        self.assertIn('bag playback failed', result.stderr)
        self.assertFalse((self.root / 'failed' / 'run.json').exists())


class ReconstructionMetricsChecks(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        module_path = Path(shutil.which('sfm-plot-results')).with_name('reconstruction_metrics.py')
        spec = importlib.util.spec_from_file_location('reconstruction_metrics', module_path)
        cls.metrics = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(cls.metrics)
        loader = importlib.machinery.SourceFileLoader('sfm_run_validation', shutil.which('sfm-run'))
        runner_spec = importlib.util.spec_from_loader(loader.name, loader)
        cls.runner = importlib.util.module_from_spec(runner_spec)
        loader.exec_module(cls.runner)

    def test_single_submap_allows_empty_graph_but_incomplete_exports_fail(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            (root/'semantic_map').mkdir()
            (root/'lidar_slam').mkdir()
            for name in ('semantic_map/map.pcd', 'semantic_map/run.json', 'semantic_map/trajectory.tum', 'lidar_slam/map.pcd'):
                (root/name).write_text('exported\n')
            trajectory = root/'lidar_slam'/'trajectory_optimized.tum'
            trajectory.write_text('100 0 0 0 0 0 0 1\n')
            bundle = root/'lidar_slam'/'map_bundle.yaml'
            bundle.write_text('submap_count: 1\nloop_edge_count: 0\n')
            (root/'lidar_slam'/'pose_graph.g2o').touch()
            self.runner.verify_dataset_files(root)
            for invalid in ('submap_count: 2\nloop_edge_count: 0\n', 'submap_count: 1\nloop_edge_count: 1\n'):
                bundle.write_text(invalid)
                with self.assertRaisesRegex(RuntimeError, 'Pose-graph export is empty'):
                    self.runner.verify_dataset_files(root)
            bundle.write_text('submap_count: 1\nloop_edge_count: 0\n')
            trajectory.write_text('100 0 0 0 0 0 0 1\n101 1 0 0 0 0 0 1\n')
            with self.assertRaisesRegex(RuntimeError, 'Pose-graph export is empty'):
                self.runner.verify_dataset_files(root)
            (root/'semantic_map'/'map.pcd').unlink()
            with self.assertRaisesRegex(RuntimeError, 'semantic_map/map.pcd'):
                self.runner.verify_dataset_files(root)

    def test_surface_distances_and_threshold_scores(self):
        # Both directed distances are [0, 1] metres: hand-computable, unsquared.
        points = np.array([[0., 0., 0.], [2., 0., 0.]])
        reference = np.array([[0., 0., 0.], [1., 0., 0.]])
        stats, forward, reverse = self.metrics.cloud_distances(points, reference, [.5, 1.], 1)
        np.testing.assert_allclose(forward, [0., 1.])
        np.testing.assert_allclose(reverse, [0., 1.])
        self.assertEqual(stats['chamfer_mean_m'], .5)
        self.assertAlmostEqual(stats['map_to_reference']['rmse_m'], math.sqrt(.5))
        self.assertEqual(stats['thresholds'][0]['f1'], .5)
        self.assertEqual(stats['thresholds'][1]['f1'], 1.)

    def test_depth_and_surface_use_raw_predictions_and_final_corrected_pose(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            cache = root/'observations'
            cache.mkdir()
            stamp = 100_000_000_000
            frame = b'custom_optical'
            data = bytearray(struct.pack('<q', stamp))
            # Original pose deliberately differs from the final optimized pose.
            data.extend(np.eye(4, dtype='<f8').tobytes(order='F'))
            data.extend(struct.pack('<4d', 1., 1., 0., 0.))
            data.extend(struct.pack('<Q', len(frame)) + frame)
            images = [(np.zeros((1, 3, 3), dtype='u1'), 16),
                      (np.full((1, 3), 2., dtype='<f4'), 5),
                      (np.ones((1, 3), dtype='<f4'), 5),
                      (np.ones((1, 3), dtype='u1'), 0),
                      (None, 0), (np.zeros((1, 3), dtype='u1'), 0),
                      (np.array([[2., 4., 0.]], dtype='<f4'), 5)]
            for image, kind in images:
                data.extend(struct.pack('<iiiQ', *(image.shape[:2] if image is not None else (0, 0)), kind,
                                        image.nbytes if image is not None else 0))
                if image is not None:
                    data.extend(image.tobytes())
            data.extend(struct.pack('<IQQQ', 1, 0, 0, 0))
            compressed = zlib.compress(data)
            record = cache/'frame-00000000.sfmz'
            record.write_bytes(struct.pack('<QQQI', 0x324c4e4a4d4653, len(data), len(compressed), zlib.crc32(data)) + compressed)
            (cache/'index.jsonl').write_text(json.dumps({'stamp_ns': stamp, 'file': record.name})+'\n')
            (root/'revision.json').write_text(json.dumps({'coordinate_frame': 'map', 'cache_relative_to_run': 'observations'}))
            (root/'depth_model.yaml').write_text('min_depth: 0.1\nmax_depth: 10.0\n')
            # A 90-degree rotation about z, then translation [1, 2, 3].
            final = np.array([[100., 1., 2., 3., 0., 0., math.sqrt(.5), math.sqrt(.5)]])
            header = ('VERSION 0.7\nFIELDS x y z depth_source\nSIZE 4 4 4 4\nTYPE F F F U\n'
                      'COUNT 1 1 1 1\nWIDTH 3\nHEIGHT 1\nPOINTS 3\nDATA binary\n')
            payload = b''.join(struct.pack('<fffI', 1., y, 5., source) for y, source in [(2., 1), (4., 2), (6., 3)])
            (root/'map.pcd').write_bytes(header.encode()+payload)
            report = {'run': {'cached_observations': 1, 'map_points': 3, 'pose_revision': 7}}
            options = {'max_frames': 1, 'points_per_frame': 3, 'max_map_points': 3, 'thresholds_m': [.05, .1], 'seed': 0}
            self.metrics.evaluate_sensors(root, report, final, options)
            result = report['sensor_agreement']
            self.assertFalse(result['independent_ground_truth'])
            self.assertFalse(result['held_out'])
            self.assertEqual(result['pose_revision'], 7)
            self.assertAlmostEqual(result['depth']['rmse_m'], math.sqrt(2.))
            self.assertEqual(result['depth']['abs_rel'], .5)
            self.assertEqual(result['depth']['delta1'], .5)
            self.assertEqual(result['depth']['invalid_predictions'], 1)
            self.assertAlmostEqual(result['depth']['valid_prediction_fraction'], 2/3)
            self.assertLess(result['surface']['groups']['all']['chamfer_mean_m'], 1e-6)
            self.assertEqual(result['surface']['groups']['all']['thresholds'][0]['f1'], 1.)
            self.assertEqual(len(result['surface']['groups']), 4)
            # Corruption must fail, rather than silently producing favourable errors.
            corrupted = bytearray(record.read_bytes())
            corrupted[24] ^= 1
            record.write_bytes(corrupted)
            with self.assertRaises(ValueError):
                self.metrics.read_observation(record, stamp)


if __name__ == '__main__':
    unittest.main(verbosity=2)
