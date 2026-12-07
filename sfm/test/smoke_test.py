#!/usr/bin/env python3
"""Run the installed mapper against synthetic calibrated RGB-D + odometry."""
import argparse
import json
import os
from pathlib import Path
import signal
import struct
import subprocess
import tempfile
import time

import rclpy
from ament_index_python.packages import get_package_prefix
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry, Path as RosPath
from rclpy.qos import DurabilityPolicy, QoSProfile
from sensor_msgs.msg import CameraInfo, Image, PointCloud2
from sensor_msgs_py import point_cloud2
from tf2_ros import StaticTransformBroadcaster


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--with-model', action='store_true')
    parser.add_argument('--millimetres', action='store_true')
    parser.add_argument('--device', choices=('cpu', 'cuda'), default='cpu')
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node('sfm_smoke_test')
    publishers = {
        'rgb': node.create_publisher(Image, '/smoke/rgb', 10),
        'depth': node.create_publisher(Image, '/smoke/depth', 10),
        'info': node.create_publisher(CameraInfo, '/smoke/info', 10),
        'odom': node.create_publisher(Odometry, '/smoke/odom', 10),
    }
    clouds, paths = [], []
    qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    cloud_sub = node.create_subscription(PointCloud2, '/sfm/cloud', clouds.append, qos)
    path_sub = node.create_subscription(RosPath, '/sfm/trajectory', paths.append, qos)
    broadcaster = StaticTransformBroadcaster(node)
    transform = TransformStamped()
    transform.header.frame_id = 'smoke_base'
    transform.child_frame_id = 'smoke_optical'
    transform.transform.translation.x = 0.25
    transform.transform.rotation.w = 1.0
    broadcaster.sendTransform(transform)
    prefix = get_package_prefix('sfm')
    process = None
    try:
        with tempfile.TemporaryDirectory(prefix='sfm-smoke-') as directory:
            output = os.path.join(directory, 'run')
            command = [os.path.join(prefix, 'lib', 'sfm', 'sfm_node'), '--ros-args',
                       '-p', 'rgb_topic:=/smoke/rgb', '-p', 'depth_topic:=/smoke/depth',
                       '-p', 'camera_topic:=/smoke/info', '-p', 'odom_topic:=/smoke/odom',
                       '-p', 'pixel_stride:=1', '-p', 'leaf_size:=0.001',
                       '-p', f'output_dir:={output}', '-p', f'device:={args.device}']
            if args.with_model:
                import torch

                class RedModel(torch.nn.Module):
                    def forward(self, x):
                        red = x[:, :1, ::2, ::2]
                        return torch.cat((torch.zeros_like(red), red), dim=1)

                model = os.path.join(directory, 'model.pt')
                torch.jit.trace(RedModel(), torch.zeros(1, 3, 2, 2)).save(model)
                command += ['-p', f'model_path:={model}']
            process = subprocess.Popen(command)
            deadline = time.monotonic() + 30
            frame = 0
            while time.monotonic() < deadline:
                if process.poll() is not None:
                    raise RuntimeError(f'mapper exited early: {process.returncode}')
                stamp = node.get_clock().now().to_msg()
                info = CameraInfo()
                info.header.stamp, info.header.frame_id = stamp, 'smoke_optical'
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
                if args.millimetres:
                    depth.encoding, depth.step = '16UC1', 4
                    depth.data = struct.pack('<4H', *([2000] * 4))
                else:
                    depth.encoding, depth.step = '32FC1', 8
                    depth.data = struct.pack('<4f', *([2.] * 4))
                odom = Odometry()
                odom.header.stamp, odom.header.frame_id = stamp, 'smoke_world'
                odom.child_frame_id = 'smoke_base'
                odom.pose.pose.position.x = 1.0
                odom.pose.pose.orientation.w = 1.0
                for name, message in [('info', info), ('rgb', rgb), ('depth', depth), ('odom', odom)]:
                    publishers[name].publish(message)
                rclpy.spin_once(node, timeout_sec=0.05)
                frame += 1
                if clouds and paths and len(paths[-1].poses) >= 3:
                    break
                time.sleep(0.05)
            assert clouds and paths and len(paths[-1].poses) >= 3, 'No mapped trajectory received'
            cloud = clouds[-1]
            assert cloud.header.frame_id == 'smoke_world', cloud.header.frame_id
            points = list(point_cloud2.read_points(cloud, field_names=['x', 'y', 'z', 'label']))
            assert len(points) == 4, len(points)
            for point in points:
                assert 1.249 < float(point['x']) < 1.271, point
                assert abs(float(point['z']) - 2.) < 1e-5, point
                assert int(point['label']) == (1 if args.with_model else 0), point
            assert abs(paths[-1].poses[-1].pose.position.x - 1.25) < 1e-6
            process.send_signal(signal.SIGINT)
            assert process.wait(timeout=20) == 0
            report = json.loads(Path(output, 'run.json').read_text())
            assert report['processed_frames'] >= 3, report
            assert report['map_points'] == 4, report
            assert report['segmentation_enabled'] == args.with_model, report
            assert Path(output, 'map.pcd').stat().st_size > 100
            assert len(Path(output, 'trajectory.tum').read_text().splitlines()) == report['processed_frames']
            print('PASS: calibrated projection, depth units, labels, bounded fusion, trajectory and export')
    finally:
        if process is not None and process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=5)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()
        node.destroy_subscription(cloud_sub)
        node.destroy_subscription(path_sub)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
