"""Published RTK-SLAM rig calibration and live component wiring."""
from pathlib import Path
import math
import tempfile
import numpy as np
import yaml
from sfm_bringup.datasets import rtk_dataset

DATASET_REVISION = '87619d2da3f345109b9a2b0d3a192a8596b4d2d3'
CALIBRATION_REVISION = 'f2921a58caf5a87c1f4f73b48c6f2a5e35f92924'


def _quaternion(rotation):
    """Unit quaternion xyzw from a proper rotation matrix."""
    matrix = np.asarray(rotation, dtype=float)
    if not np.allclose(matrix.T @ matrix, np.eye(3), atol=1e-5) or not np.isclose(np.linalg.det(matrix), 1., atol=1e-5):
        raise ValueError('Calibration rotation is not a proper orthogonal matrix')
    trace = float(np.trace(matrix))
    if trace > 0:
        s = math.sqrt(trace + 1.) * 2
        q = [(matrix[2,1]-matrix[1,2])/s, (matrix[0,2]-matrix[2,0])/s,
             (matrix[1,0]-matrix[0,1])/s, s/4]
    else:
        i = int(np.argmax(np.diag(matrix)))
        j, k = (i+1)%3, (i+2)%3
        s = math.sqrt(1. + matrix[i,i]-matrix[j,j]-matrix[k,k]) * 2
        q = [0., 0., 0., 0.]
        q[i] = s/4; q[j] = (matrix[j,i]+matrix[i,j])/s
        q[k] = (matrix[k,i]+matrix[i,k])/s; q[3] = (matrix[k,j]-matrix[j,k])/s
    q = np.asarray(q); q /= np.linalg.norm(q)
    return q.tolist()


def _edge(name, parent, child, transform):
    transform = np.asarray(transform, dtype=float)
    if transform.shape != (4,4) or not np.isfinite(transform).all() or not np.allclose(transform[3], [0,0,0,1]):
        raise ValueError('Expected finite homogeneous 4x4 calibration')
    return {'name': name, 'parent': parent, 'child': child,
            'translation': transform[:3,3].tolist(), 'quaternion': _quaternion(transform[:3,:3])}


def build_profile(calibration_path, output_root, dense_depth=False, dataset='rtk-slam-construction2'):
    recording = rtk_dataset(dataset)
    calibration = yaml.safe_load(Path(calibration_path).read_text())
    camera = calibration['cam0']
    if camera['camera_model'] != 'pinhole' or camera['distortion_model'] != 'radtan':
        raise ValueError('The RTK-SLAM adapter expects the published pinhole/radtan camera')
    # Publisher calls this T_lidar_imu but explicitly documents LiDAR -> IMU;
    # its translation is the LiDAR origin expressed in the IMU frame.
    imu_from_lidar = np.asarray(calibration['lidar0']['T_lidar_imu'], dtype=float)
    imu_from_camera = np.linalg.inv(np.asarray(camera['T_cam_imu'], dtype=float))
    lidar_edge = _edge('imu_to_lidar', 'imu_link', 'lidar_link', imu_from_lidar)
    camera_edge = _edge('imu_to_camera', 'imu_link', 'camera_optical', imu_from_camera)
    lidar_extrinsic = lidar_edge['quaternion'] + lidar_edge['translation']
    graph_path = Path('/opt/lidar_slam/share/integration/graph.yaml')
    graph = yaml.safe_load(graph_path.read_text())['graph_based_slam']['ros__parameters']
    slam_output = Path(output_root) / 'lidar_slam'
    graph.update({'use_odom_input': True, 'publish_map_to_odom_tf': True,
                  'odom_cloud_sync_use_exact_time': True, 'odom_cloud_sync_queue_size': 100,
                  'extrinsic_lidar2base_quat_xyzw_xyz': lidar_extrinsic,
                  'use_save_map_in_loop': False, 'use_gnss': False,
                  'map_save_dir': str(slam_output),
                  'save_pose_graph_path': str(slam_output/'pose_graph.g2o')})
    rko = {'lidar_topic': '/livox/points', 'imu_topic': '/livox/imu',
           'base_frame': 'imu_link', 'lidar_frame': 'lidar_link', 'imu_frame': 'imu_link',
           'odom_frame': 'odom', 'odom_topic': '/rko_lio/odometry',
           'deskewed_scan_topic': '/rko_lio/frame', 'publish_deskewed_scan': True,
           'publish_local_map': False, 'publisher_queue_depth': 30,
           'extrinsic_imu2base_quat_xyzw_xyz': [0.,0.,0.,1.,0.,0.,0.],
           'extrinsic_lidar2base_quat_xyzw_xyz': lidar_extrinsic,
           'imu_acceleration_unit': 'auto', 'initialization_phase': True,
           'deskew': True, 'voxel_size': 0.5, 'min_range': 1., 'max_range': 100.,
           'double_downsample': False, 'dump_results': True,
           'results_dir': str(slam_output), 'run_name': recording['sequence']}
    return {
        'schema_version': 1, 'name': f"rtk_slam_{recording['sequence']}_live",
        'topics': {'rgb': '/sfm/input/rgb', 'depth': '/sfm/input/depth',
                   'camera_info': '/sfm/input/camera_info', 'odometry': '/sfm/input/odometry',
                   'alignment': '/sfm/input/alignment', 'optimized_path': '/modified_path',
                   'correction_odometry': '/rko_lio/odometry'},
        'static_transforms': [lidar_edge, camera_edge],
        'mapper': {'pixel_stride': 4 if dense_depth else 1, 'leaf_size': 0.1, 'max_depth': 30.,
                   'max_voxels': 5000000, 'sync_slop': 0.005, 'sync_queue_size': 100,
                   'enable_pose_correction': True, 'optimized_frame': 'map'},
        'playback_topics': ['/camera/image_raw/compressed', '/livox/points', '/livox/imu'],
        'finish_services': [{'name': '/map_save', 'type': 'std_srvs/srv/Empty', 'timeout': 120.}],
        'adapters': [
            {'package': 'rko_lio', 'plugin': 'rko_lio::ros::OnlineNode',
             'name': 'rko_lio', 'parameters': rko},
            {'package': 'graph_based_slam', 'plugin': 'graphslam::GraphBasedSlamComponent',
             'name': 'graph_based_slam', 'parameters': graph,
             'remappings': [['odom_input','/rko_lio/odometry'], ['cloud_input','/rko_lio/frame']]},
            {'package': 'sfm_adapters', 'plugin': 'sfm_adapters::LidarRgbd', 'name': 'lidar_rgbd',
             'parameters': {'compressed_topic': camera['rostopic'], 'cloud_topic': '/rko_lio/frame',
                            'odom_topic': '/rko_lio/odometry', 'optical_frame': 'camera_optical',
                            'intrinsics': [float(x) for x in camera['intrinsics']],
                            'distortion': [float(x) for x in camera['distortion_coeffs']],
                            'source_width': int(camera['resolution'][0]),
                            'source_height': int(camera['resolution'][1]),
                            'width': 800, 'height': 600, 'frame_stride': 2,
                            # Official released image stamps already include Kalibr's offset.
                            'camera_time_offset': 0., 'max_image_age': 0.08, 'max_pose_gap': 0.25},
             'remappings': [['rgb/image','/sfm/input/rgb'], ['depth/image','/sfm/input/depth'],
                            ['depth/overlay','/sfm/input/alignment'],
                            ['camera_info','/sfm/input/camera_info'], ['camera_odometry','/sfm/input/odometry']]},
        ],
    }


def playback_view(bag_path):
    """Normalize converted metadata without changing the checksum-verified dataset."""
    bag_path = Path(bag_path)
    metadata = yaml.safe_load((bag_path/'metadata.yaml').read_text())
    info = metadata['rosbag2_bagfile_information']
    required = {'/camera/image_raw/compressed': 'sensor_msgs/msg/CompressedImage',
                '/livox/points': 'sensor_msgs/msg/PointCloud2', '/livox/imu': 'sensor_msgs/msg/Imu'}
    actual = {}
    for entry in info['topics_with_message_count']:
        topic = entry['topic_metadata']; actual[topic['name']] = topic['type']
        if topic.get('offered_qos_profiles') == '':
            # rosbag2 v8 encodes QoS as a YAML string; v9 uses a sequence.
            topic['offered_qos_profiles'] = '[]' if info['version'] < 9 else []
    for topic, type_name in required.items():
        if actual.get(topic) != type_name:
            raise ValueError(f'Dataset is missing {topic} ({type_name})')
    temporary = tempfile.TemporaryDirectory(prefix='sfm-playback-')
    root = Path(temporary.name)
    for filename in info['relative_file_paths']:
        if Path(filename).name != filename:
            raise ValueError('Unexpected nested bag file path')
        source = (bag_path/filename).resolve(strict=True)
        (root/filename).symlink_to(source)
    (root/'metadata.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
    return root, temporary
