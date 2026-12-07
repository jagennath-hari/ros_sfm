#!/usr/bin/env python3
"""Run inside the final image: verify playback completion, interruption and errors."""
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time
import unittest
import yaml
import uuid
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
        self.assertGreater(metrics['progress_events_received'], 0)
        self.assertEqual(metrics['run']['map_points'], report['map_points'])
        for name in ('trajectory', 'checkpoint_errors', 'run_summary', 'processing_progress'):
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


if __name__ == '__main__':
    unittest.main(verbosity=2)
