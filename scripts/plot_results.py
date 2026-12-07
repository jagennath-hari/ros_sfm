#!/usr/bin/env python3
"""Offline Matplotlib reports and surveyed-checkpoint evaluation of saved runs."""
import argparse
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import sys
import tempfile

import numpy as np
import yaml
from reconstruction_metrics import evaluate_sensors, plot_sensor_metrics, write_tables

REFERENCE_REVISION = 'f2921a58caf5a87c1f4f73b48c6f2a5e35f92924'
REFERENCE_URL = 'https://github.com/Willyzw/rtk-slam-eval'
REFERENCE_FILES = {'ground_truth/construction_seq1.csv': '5a2d84efc9b5588044564b38cc178486ab4eea4e7448db8e410ac9dc4dbe37e7', 'ground_truth/construction_seq2.csv': '0a931e8d1f2a17ca0ea9422884787a650cd906c832e4aec0fdc7f6041cbecadb', 'ground_truth/stadtgarten_seq1.csv': '81111d6507ab27b5a4095ddf7af0972f64b6636cd3aa55c380daa74e948b827c', 'ground_truth/stadtgarten_seq2.csv': 'd2195027df9a0ad5268f3717e42c1d064f0c1d0b6e766ff36eeda94fd40a7ff8', 'calib/calib.yaml': '5122c12b6fff44cf6ebea2e41f9ad80e1d24b342dce3e6966e69f8ebf63bb9c7'}


def read_json(path):
    return json.loads(path.read_text()) if path.is_file() else {}


def trajectory(path):
    rows = np.loadtxt(path, comments='#', ndmin=2)
    if rows.size == 0 or rows.shape[1] != 8 or not np.isfinite(rows).all():
        raise ValueError(f'Expected finite TUM poses: {path}')
    if np.any(np.diff(rows[:, 0]) <= 0):
        raise ValueError(f'Non-increasing trajectory timestamps: {path}')
    norms = np.linalg.norm(rows[:, 4:8], axis=1)
    if np.any(norms < 1e-8):
        raise ValueError(f'Invalid trajectory quaternion: {path}')
    rows[:, 4:8] /= norms[:, None]
    return rows


def rotation(q):
    q = np.asarray(q, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all() or np.linalg.norm(q) < 1e-8:
        raise ValueError('Invalid static-transform quaternion')
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def static_transform(profile, target, source):
    """Return target-from-source using the actual run's static TF edges."""
    edges = {}
    for edge in profile.get('static_transforms', []):
        matrix = np.eye(4)
        matrix[:3, :3] = rotation(edge['quaternion'])
        matrix[:3, 3] = edge['translation']
        if not np.isfinite(matrix).all():
            raise ValueError('Non-finite static transform')
        parent, child = edge['parent'], edge['child']
        edges.setdefault(child, []).append((parent, matrix))
        edges.setdefault(parent, []).append((child, np.linalg.inv(matrix)))
    pending, seen = [(source, np.eye(4))], set()
    while pending:
        frame, transform = pending.pop()
        if frame == target:
            return transform
        if frame in seen:
            continue
        seen.add(frame)
        pending.extend((other, matrix @ transform) for other, matrix in edges.get(frame, []) if other not in seen)
    raise ValueError(f'No calibrated static transform from {source} to {target}')


def offset_positions(poses, offset):
    """Move each pose origin to a fixed physical reference point."""
    v = poses[:, 4:7]
    w = poses[:, 7:8]
    rotated = offset + 2 * np.cross(v, np.cross(v, offset) + w * offset)
    return poses[:, 1:4] + rotated


def rigid_alignment(source, target):
    if len(source) < 3 or np.linalg.matrix_rank(source-source.mean(0)) < 2 or np.linalg.matrix_rank(target-target.mean(0)) < 2:
        raise ValueError('At least three non-collinear surveyed checkpoint matches are required')
    source_center, target_center = source.mean(0), target.mean(0)
    u, _, vt = np.linalg.svd((source-source_center).T @ (target-target_center))
    correction = np.eye(3)
    correction[2, 2] = 1. if np.linalg.det(vt.T @ u.T) >= 0 else -1.
    r = vt.T @ correction @ u.T
    return r, target_center-r @ source_center


def associate(timestamps, positions, checkpoints, max_dt):
    matches = {}
    for checkpoint in checkpoints:
        time = checkpoint['timestamp']
        # Do not use an endpoint outside the actually observed time interval.
        if time < timestamps[0] or time > timestamps[-1]:
            continue
        right = np.searchsorted(timestamps, time)
        candidates = {max(0, right-1), min(len(timestamps)-1, right)}
        index = min(candidates, key=lambda i: (abs(timestamps[i]-time), i))
        dt = float(timestamps[index]-time)
        if abs(dt) <= max_dt:
            matches[checkpoint['point_id']] = {'checkpoint': checkpoint, 'position': positions[index], 'time_offset_s': dt}
    return matches


def evaluate(root, reference_root, max_dt):
    semantic_root = root/'semantic_map' if (root/'semantic_map'/'run.json').is_file() else root
    semantic = (semantic_root/'current').resolve() if (semantic_root/'current').is_dir() else semantic_root
    run = read_json(semantic/'run.json')
    if not run:
        raise ValueError('No exported run.json: save the map before generating plots')
    pipeline = read_json(root/'pipeline.json')
    revision = read_json(semantic/'revision.json')
    for key in ('map_revision', 'pose_revision'):
        if key in revision and run.get(key) != revision[key]:
            raise ValueError(f'Inconsistent saved {key}')
    profile = yaml.safe_load((root/'profile.yaml').read_text()) if (root/'profile.yaml').is_file() else {}
    profile = profile or {}
    bundle_path = root/'lidar_slam'/'map_bundle.yaml'
    bundle = yaml.safe_load(bundle_path.read_text()) if bundle_path.is_file() else {}
    report = {'schema_version': 1, 'generator': 'ros_sfm.matplotlib_report', 'run': run,
              'pipeline': pipeline, 'source_map_directory': str(semantic), 'loop_edges': (bundle or {}).get('loop_edge_count'),
              'accuracy': {'available': False, 'absolute_georeferenced_accuracy_available': False,
                           'dense_map_accuracy_available': False, 'reason': 'No surveyed checkpoint reference configured'},
              'notes': ['Checkpoint errors measure platform position, not dense surface reconstruction accuracy.',
                        'Region counts, feature coverage and stored agreement are diagnostics, not semantic accuracy.',
                        'Replay read time overlaps processing; stage durations must not be added.']}
    traces, details = {}, {}
    try:
        camera = trajectory(semantic/'trajectory.tum')
        traces['saved_camera'] = {'time': camera[:, 0], 'position': camera[:, 1:4], 'label': 'Saved camera trajectory'}
    except (OSError, ValueError) as error:
        report['notes'].append(str(error))
        camera = None
    sequence = pipeline.get('sequence', '')
    gt_path = reference_root/'ground_truth'/f'{sequence}.csv'
    if not sequence or Path(sequence).name != sequence or not gt_path.is_file():
        return report, traces, details, None
    for relative in (f'ground_truth/{sequence}.csv', 'calib/calib.yaml'):
        if relative not in REFERENCE_FILES or hashlib.sha256((reference_root/relative).read_bytes()).hexdigest() != REFERENCE_FILES[relative]:
            raise ValueError(f'Official reference checksum mismatch: {relative}; use evaluation revision {REFERENCE_REVISION}')
    with gt_path.open(newline='') as source:
        checkpoints = []
        for row in csv.DictReader(source):
            point = {'point_id': row['point_id'], 'timestamp': float(row['timestamp']), 'env': row['env'],
                     'position': np.array([float(row[key]) for key in ('easting', 'northing', 'height')])}
            if not np.isfinite(point['position']).all() or not math.isfinite(point['timestamp']):
                raise ValueError('Non-finite surveyed checkpoint')
            checkpoints.append(point)
    if len({p['point_id'] for p in checkpoints}) != len(checkpoints):
        raise ValueError('Duplicate surveyed checkpoint IDs')
    calibration_path = reference_root/'calib'/'calib.yaml'
    calibration = yaml.safe_load(calibration_path.read_text())
    imu_base = np.asarray(calibration['reference_offsets']['base_center'], dtype=float)
    if imu_base.shape != (3,) or not np.isfinite(imu_base).all():
        raise ValueError('Invalid surveyed rig reference offset')
    adapters = profile.get('adapters', [])
    rko = next((a.get('parameters', {}) for a in adapters if a.get('package') == 'rko_lio'), {})
    camera_adapter = next((a.get('parameters', {}) for a in adapters if a.get('package') == 'sfm_adapters'), {})
    imu_frame = rko.get('imu_frame', 'imu_link')
    camera_frame = camera_adapter.get('optical_frame')
    if not camera_frame:
        report['accuracy']['reason'] = 'Actual run camera/IMU reference frames are unavailable'
        return report, traces, details, gt_path
    candidates = {}
    if camera is not None:
        try:
            camera_imu = static_transform(profile, camera_frame, imu_frame)
            offset = camera_imu[:3, :3] @ imu_base + camera_imu[:3, 3]
            candidates['final_mapping'] = (camera, offset_positions(camera, offset), 'Final mapping poses (base center)')
        except ValueError as error:
            report['notes'].append(str(error))
    online_paths = sorted((root/'lidar_slam').glob('**/*_tum_*.txt'))
    if len(online_paths) == 1:
        try:
            online = trajectory(online_paths[0])
            body = rko.get('base_frame', imu_frame)
            body_imu = static_transform(profile, body, imu_frame)
            offset = body_imu[:3, :3] @ imu_base + body_imu[:3, 3]
            candidates['online_lio'] = (online, offset_positions(online, offset), 'Online LiDAR odometry (base center)')
        except (OSError, ValueError) as error:
            report['notes'].append(str(error))
    elif len(online_paths) > 1:
        report['notes'].append('Multiple online trajectories found; no online baseline was selected automatically.')
    matches = {name: associate(poses[:, 0], positions, checkpoints, max_dt)
               for name, (poses, positions, _) in candidates.items()}
    active = [name for name, values in matches.items() if len(values) >= 3]
    common = set.intersection(*(set(matches[name]) for name in active)) if active else set()
    if len(common) < 3 and 'final_mapping' in active:
        active, common = ['final_mapping'], set(matches['final_mapping'])
        report['notes'].append('Online comparison unavailable: fewer than three common checkpoint matches.')
    ordered = [p for p in checkpoints if p['point_id'] in common]
    report['accuracy'].update({'reference': 'independently surveyed base-center positions',
        'sequence': sequence, 'coordinate_system': 'ETRS89 / UTM zone 32N', 'ground_truth_points': len(checkpoints),
        'matching': 'nearest estimated pose; no extrapolation', 'max_time_difference_s': max_dt,
        'alignment': 'one SE(3) rigid transform per trajectory on the same common checkpoints; fixed scale 1.0',
        'source_url': f'{REFERENCE_URL}/blob/{REFERENCE_REVISION}/ground_truth/{sequence}.csv',
        'source_revision': REFERENCE_REVISION,
        'reference_license': 'CC BY 4.0',
        'reference_attribution': 'RTK-SLAM Dataset: Wei Zhang, Vincent Ress, David Skuddis, Uwe Soergel and Norbert Haala, University of Stuttgart', 'reference_sha256': hashlib.sha256(gt_path.read_bytes()).hexdigest(),
        'calibration_sha256': hashlib.sha256(calibration_path.read_bytes()).hexdigest(),
        'matched_points_by_method': {name: len(values) for name, values in matches.items()},
        'unmatched_checkpoint_ids_by_method': {name: [p['point_id'] for p in checkpoints if p['point_id'] not in values] for name, values in matches.items()},
        'common_checkpoint_ids': [p['point_id'] for p in ordered], 'methods': {}})
    if len(ordered) < 3:
        report['accuracy']['reason'] = 'Fewer than three common visited checkpoints; no aligned position error can be estimated'
        return report, traces, details, gt_path
    reference = np.stack([p['position'] for p in ordered])
    origin = reference[0].copy()
    for name in active:
        positions = np.stack([matches[name][p['point_id']]['position'] for p in ordered])
        try:
            r, t = rigid_alignment(positions, reference-origin)
        except ValueError as error:
            report['notes'].append(str(error))
            continue
        aligned = positions @ r.T + t
        residual = aligned-(reference-origin)
        distance = np.linalg.norm(residual, axis=1)
        stats = {'checkpoint_count': len(distance), 'rmse_3d_m': float(np.sqrt(np.mean(distance**2))),
                 'median_3d_m': float(np.median(distance)), 'p95_3d_m': float(np.percentile(distance, 95)),
                 'max_3d_m': float(np.max(distance)), 'horizontal_rmse_m': float(np.sqrt(np.mean(np.sum(residual[:, :2]**2, axis=1)))),
                 'vertical_rmse_m': float(np.sqrt(np.mean(residual[:, 2]**2))),
                 'scale': 1.0, 'max_association_time_offset_s': max(abs(matches[name][p['point_id']]['time_offset_s']) for p in ordered),
                 'rotation': r.tolist(), 'translation_to_utm_m': (t+origin).tolist()}
        report['accuracy']['methods'][name] = stats
        poses, all_positions, label = candidates[name]
        traces[name] = {'time': poses[:, 0], 'position': all_positions @ r.T+t, 'label': label}
        details[name] = {'checkpoints': ordered, 'reference': reference-origin, 'aligned': aligned,
                         'residual': residual, 'distance': distance,
                         'time_offset': [matches[name][p['point_id']]['time_offset_s'] for p in ordered]}
    report['accuracy']['available'] = bool(details)
    report['accuracy']['reason'] = None if details else 'Checkpoint geometry cannot constrain a rigid alignment'
    report['accuracy']['plot_origin_utm_m'] = origin.tolist()
    return report, traces, details, gt_path


def plots(report, traces, details, root, destination, sensor_details):
    os.environ.setdefault('MPLCONFIGDIR', str(Path(tempfile.gettempdir())/f'ros-sfm-matplotlib-{os.getuid()}'))
    import matplotlib
    matplotlib.use('Agg', force=True)
    import matplotlib.pyplot as plt
    plt.rcParams.update({'figure.dpi': 130, 'savefig.dpi': 180, 'font.size': 10, 'axes.spines.top': False,
                         'axes.spines.right': False, 'axes.grid': True, 'grid.alpha': .2, 'pdf.fonttype': 42})
    report['matplotlib_version'] = matplotlib.__version__
    artifacts = []
    def save(figure, name, note):
        figure.text(.02, .015, note, fontsize=8, color='#555555', wrap=True)
        figure.tight_layout(rect=(0, .07, 1, .95))
        for extension in ('png', 'pdf'):
            filename=f'{name}.{extension}';figure.savefig(destination/filename);artifacts.append(filename)
        plt.close(figure)
    def unavailable(axis, message):
        axis.text(.5, .5, message, ha='center', va='center', transform=axis.transAxes, wrap=True)
        axis.set_axis_off()
    fig, ax = plt.subplots(figsize=(10, 7))
    fig.suptitle('Trajectory and surveyed checkpoints')
    if details:
        for name in details:
            trace = traces[name];ax.plot(trace['position'][:, 0], trace['position'][:, 1], lw=1.1, label=trace['label'])
        reference = next(iter(details.values()))['reference']
        ax.scatter(reference[:, 0], reference[:, 1], marker='x', c='black', s=40, label='Surveyed checkpoints', zorder=5)
        ax.legend();ax.set_xlabel('Easting relative to report origin [m]');ax.set_ylabel('Northing relative to report origin [m]');ax.set_aspect('equal', adjustable='datalim')
    elif 'saved_camera' in traces:
        positions=traces['saved_camera']['position'];ax.plot(positions[:, 0], positions[:, 1], color='#1764ab')
        ax.set_xlabel('Saved-frame x [m]');ax.set_ylabel('Saved-frame y [m]');ax.set_aspect('equal', adjustable='datalim')
    else:
        unavailable(ax, 'No exported trajectory samples')
    save(fig, 'trajectory', 'Reference: RTK-SLAM (Zhang et al.), CC BY 4.0. Base-center trajectories are SE(3) aligned with scale 1.0; otherwise saved camera poses only.')
    fig, axes=plt.subplots(1, 2, figsize=(13, 5))
    fig.suptitle('Surveyed-checkpoint position error — SE(3) aligned')
    if details:
        for name, values in details.items():
            elapsed=np.array([p['timestamp'] for p in values['checkpoints']]);elapsed-=elapsed[0]
            stats=report['accuracy']['methods'][name]
            label=f"{traces[name]['label']} (RMSE {stats['rmse_3d_m']:.3f} m)"
            axes[0].plot(elapsed, values['distance'], 'o-', lw=1.2, ms=4, label=label)
            axes[1].step(np.sort(values['distance']), np.arange(1,len(elapsed)+1)/len(elapsed)*100, where='post', label=traces[name]['label'])
        axes[0].set_xlabel('Time since first matched checkpoint [s]');axes[0].set_ylabel('3D position error [m]');axes[0].legend(fontsize=8)
        axes[1].set_xlabel('3D position error [m]');axes[1].set_ylabel('Matched checkpoints [%]');axes[1].set_ylim(0,105)
    else:
        for axis in axes:unavailable(axis, report['accuracy']['reason'])
    save(fig, 'checkpoint_errors', 'RTK-SLAM surveyed points (Zhang et al., CC BY 4.0); SE(3) fitted on common points. Position error, not absolute georeferencing or dense map accuracy.')
    run=report['run'];fig, axes=plt.subplots(2,2,figsize=(12,8));fig.suptitle('Mapping diagnostics')
    def bars(axis, labels, values, title, unit):
        containers=axis.barh(labels, values, color=['#1764ab', '#429e71', '#b57b24', '#7561a7'][:len(labels)])
        axis.bar_label(containers, fmt='%.2f' if unit=='seconds' else '%.0f', padding=4)
        axis.set_title(title);axis.set_xlabel(unit);axis.set_xlim(0,max([1]+values)*1.2)
    bars(axes[0,0], ['Processed','Rejected'], [run.get('processed_frames',0),run.get('rejected_frames',0)], 'Mapper input decisions', 'frames')
    total=run.get('map_points',0);assigned=run.get('feature_mapped_points',0)
    bars(axes[0,1], ['Feature assigned','Unassigned'], [assigned,max(0,total-assigned)], 'Retained map support', 'voxels')
    bars(axes[1,0], ['Regions','Objects','Object relations'], [run.get('scene_regions',0),run.get('scene_objects',0),run.get('object_relations',0)], 'Scene graph', 'count')
    timing=[('Elapsed','reconstruction_seconds'),('Read/decode','reconstruction_read_seconds'),('Geometry','reconstruction_geometry_seconds'),('Fusion','reconstruction_fusion_seconds')]
    available=[(label,run[key]) for label,key in timing if key in run]
    if available:bars(axes[1,1], [a for a,_ in available], [float(b) for _,b in available], 'Replay timings (overlapping)', 'seconds')
    else:unavailable(axes[1,1], 'Replay stage timings were not recorded')
    save(fig, 'run_summary', 'Counts are diagnostics, not accuracy. Rejected frames exclude upstream skips. Read/decode overlaps fusion; durations are not additive.')
    fig, axes=plt.subplots(1,2,figsize=(12,5));fig.suptitle('Observed mapping progress')
    performance=root/'performance.csv'
    if performance.is_file():
        with performance.open(newline='') as source:rows=list(csv.DictReader(source))
    else:rows=[]
    if rows:
        wall=np.array([float(r['wall_seconds']) for r in rows]);count=np.array([int(r['event_count']) for r in rows])
        axes[0].plot(wall,count,color='#1764ab');axes[0].set_xlabel('Recording wall time [s]');axes[0].set_ylabel('Received completion events')
        width=5.;edges=np.arange(0,max(width,wall[-1])+width,width);hist,_=np.histogram(wall,bins=edges)
        axes[1].step(edges[:-1],hist/width,where='post',color='#429e71');axes[1].set_xlabel('Recording wall time [s]');axes[1].set_ylabel('Completion events / second (5 s bins)')
        report['progress_events_received']=len(rows)
    else:
        for axis in axes:unavailable(axis, 'Live progress was not recorded for this run')
    save(fig,'processing_progress','Observed ROS completion notifications, not model latency or an upstream frame-drop measurement.')
    plot_sensor_metrics(plt, report['sensor_agreement'], sensor_details, save, unavailable)
    return artifacts


def generate(root, output, reference_root, max_dt, sensor_options):
    report, traces, details, gt_path=evaluate(root,reference_root,max_dt)
    semantic = Path(report['source_map_directory'])
    camera = trajectory(semantic/'trajectory.tum') if 'saved_camera' in traces else None
    sensor_details = evaluate_sensors(semantic, report, camera, sensor_options)
    output.parent.mkdir(parents=True,exist_ok=True)
    with tempfile.TemporaryDirectory(prefix='.sfm-report-',dir=output.parent) as temporary:
        staging=Path(temporary);artifacts=plots(report,traces,details,root,staging,sensor_details)
        artifacts.extend(write_tables(report['sensor_agreement'], sensor_details, staging))
        fields=['method','point_id','environment','checkpoint_timestamp','time_offset_s','dx_m','dy_m','dz_m','error_3d_m']
        with (staging/'checkpoint_errors.csv').open('w',newline='') as target:
            writer=csv.DictWriter(target,fieldnames=fields);writer.writeheader()
            for name,data in details.items():
                for i,point in enumerate(data['checkpoints']):
                    writer.writerow(dict(zip(fields,[name,point['point_id'],point['env'],point['timestamp'],data['time_offset'][i],*data['residual'][i],data['distance'][i]])))
        artifacts.append('checkpoint_errors.csv')
        if gt_path:
            shutil.copyfile(gt_path,staging/'ground_truth.csv');artifacts.append('ground_truth.csv')
            shutil.copyfile(reference_root/'calib'/'calib.yaml',staging/'reference_calibration.yaml');artifacts.append('reference_calibration.yaml')
        report['artifacts']=artifacts
        (staging/'metrics.json').write_text(json.dumps(report,indent=2,allow_nan=False)+'\n')
        output.mkdir(parents=True,exist_ok=True)
        # Manifest is the completion marker; exports are never modified.
        for name in artifacts:os.replace(staging/name,output/name)
        os.replace(staging/'metrics.json',output/'metrics.json')
    return report


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run',type=Path,required=True)
    parser.add_argument('--output',type=Path)
    candidates=[Path('/opt/sfm-reference/rtk-slam'),Path(__file__).resolve().parents[1]/'external'/'rtk_slam_eval']
    parser.add_argument('--reference-root',type=Path,help='Pinned official RTK-SLAM evaluation data directory',default=next((p for p in candidates if p.is_dir()),candidates[0]))
    parser.add_argument('--max-time-difference',type=float,default=.25)
    parser.add_argument('--sensor-max-frames',type=int,default=128,help='Evenly spaced cached frames for sensor agreement')
    parser.add_argument('--sensor-points-per-frame',type=int,default=4096,help='Maximum uniformly sampled measured pixels per frame')
    parser.add_argument('--sensor-max-map-points',type=int,default=200000,help='Maximum uniformly sampled map points before frustum cropping')
    parser.add_argument('--sensor-thresholds',type=float,nargs='+',default=[.05,.10,.20],metavar='METRES')
    parser.add_argument('--sensor-seed',type=int,default=0)
    args=parser.parse_args()
    if not math.isfinite(args.max_time_difference) or args.max_time_difference<=0:parser.error('Time tolerance must be positive and finite')
    if (not 1<=args.sensor_max_frames<=8192 or not 1<=args.sensor_points_per_frame<=65536 or
            args.sensor_max_frames*args.sensor_points_per_frame>2000000 or not 1<=args.sensor_max_map_points<=1000000 or args.sensor_seed<0):
        parser.error('Sensor budgets must be positive: at most 8192 frames, 2,000,000 reference samples and 1,000,000 map samples')
    if any(not math.isfinite(t) or t<=0 for t in args.sensor_thresholds):parser.error('Surface thresholds must be positive and finite')
    sensor_options={'max_frames':args.sensor_max_frames,'points_per_frame':args.sensor_points_per_frame,
                    'max_map_points':args.sensor_max_map_points,'thresholds_m':sorted(set(args.sensor_thresholds)),'seed':args.sensor_seed}
    root=args.run.resolve();output=args.output or root/'plots'
    report=generate(root,output,args.reference_root,args.max_time_difference,sensor_options)
    for name,values in report['accuracy'].get('methods',{}).items():
        print(f"{name}: aligned checkpoint RMSE {values['rmse_3d_m']:.3f} m ({values['checkpoint_count']} matched points)")
    if not report['accuracy']['available']:print('Checkpoint accuracy unavailable: '+report['accuracy']['reason'])
    sensors=report['sensor_agreement']
    if sensors['depth']['available']:
        values=sensors['depth']
        print(f"Depth sensor agreement: RMSE {values['rmse_m']:.3f} m, AbsRel {values['abs_rel']:.3f}, valid prediction coverage {values['valid_prediction_fraction']:.1%}")
    if sensors['surface']['available']:
        values=sensors['surface']['groups']['all']
        print(f"Surface sensor agreement: mean Chamfer {values['chamfer_mean_m']:.3f} m (sampled measured reference; not independent ground truth)")
    print(f'Matplotlib plots and metrics saved to {output}',flush=True)


if __name__=='__main__':
    try:
        main()
    except Exception as error:
        print(f'sfm-plot-results: {error}', file=sys.stderr)
        sys.exit(1)
