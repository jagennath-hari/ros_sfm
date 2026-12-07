"""Bounded offline sensor-agreement evaluation of immutable mapping exports.

References here participated in fusion. None of these measurements is an
independent reconstruction benchmark or a held-out evaluation.
"""
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import struct
import time
import zlib

import numpy as np
import scipy
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
import yaml


class RecordReader:
    def __init__(self, data):
        self.data = data
        self.offset = 0

    def take(self, size):
        if size < 0 or size > len(self.data) - self.offset:
            raise ValueError('Truncated observation record')
        begin = self.offset
        self.offset += size
        return memoryview(self.data)[begin:self.offset]

    def scalar(self, code):
        return struct.unpack('<' + code, self.take(struct.calcsize('<' + code)))[0]

    def array(self, dtype, maximum):
        count = self.scalar('Q')
        if count > maximum:
            raise ValueError('Observation array exceeds schema limits')
        return np.frombuffer(self.take(count * np.dtype(dtype).itemsize), dtype=dtype)

    def matrix(self):
        rows, cols, kind, size = struct.unpack('<iiiQ', self.take(20))
        if rows == cols == size == 0:
            return None
        types = {0: ('u1', 1), 16: ('u1', 3), 2: ('<u2', 1), 5: ('<f4', 1)}
        if kind not in types or not 0 < rows <= 8192 or not 0 < cols <= 8192:
            raise ValueError('Invalid cached image shape/type')
        dtype, channels = types[kind]
        if size != rows * cols * channels * np.dtype(dtype).itemsize or size > 256 << 20:
            raise ValueError('Invalid cached image byte count')
        shape = (rows, cols, channels) if channels > 1 else (rows, cols)
        return np.frombuffer(self.take(size), dtype=dtype).reshape(shape)


def read_observation(path, stamp):
    """Read the C++ journal schema, checking size, zlib stream and CRC."""
    if not 28 <= path.stat().st_size <= 300 << 20:
        raise ValueError(f'Invalid observation file size: {path}')
    encoded = path.read_bytes()
    schema, raw_size, compressed_size, checksum = struct.unpack('<QQQI', encoded[:28])
    if schema not in (0x314c4e4a4d4653, 0x324c4e4a4d4653) or raw_size > 256 << 20 or compressed_size != len(encoded) - 28:
        raise ValueError(f'Invalid observation header: {path}')
    decoder = zlib.decompressobj()
    data = decoder.decompress(encoded[28:], raw_size + 1)
    if len(data) != raw_size or not decoder.eof or decoder.unused_data or decoder.unconsumed_tail or zlib.crc32(data) != checksum:
        raise ValueError(f'Observation checksum/decompression failed: {path}')
    reader = RecordReader(data)
    actual_stamp = reader.scalar('q')
    original_pose = np.frombuffer(reader.take(128), dtype='<f8').reshape(4, 4, order='F')
    intrinsics = np.frombuffer(reader.take(32), dtype='<f8')
    frame = reader.array('u1', 4096).tobytes().decode('utf-8')
    bgr, depth, weight, source, regions, labels, prediction = [reader.matrix() for _ in range(7)]
    dimension = reader.scalar('I') if schema == 0x324c4e4a4d4653 else 512
    if not 1 <= dimension <= 4096:
        raise ValueError('Invalid cached feature dimension')
    embeddings = reader.array('<f4', dimension * 4096)
    confidence = reader.array('<f4', 4096)
    prior = reader.array('<u4', 4096)
    if actual_stamp != stamp or reader.offset != len(data) or len(embeddings) != len(confidence) * dimension or len(prior) != len(confidence):
        raise ValueError('Inconsistent observation metadata')
    if not np.isfinite(original_pose).all() or not np.isfinite(intrinsics).all() or np.any(intrinsics[:2] <= 0):
        raise ValueError('Invalid cached camera calibration/pose')
    if depth is None or depth.dtype != np.dtype('<f4') or source is None or source.dtype != np.dtype('u1') or source.shape != depth.shape:
        raise ValueError('Invalid cached measured depth/provenance')
    if prediction is not None and (prediction.shape != depth.shape or prediction.dtype != np.dtype('<f4')):
        raise ValueError('Invalid cached prediction exceptions')
    return {'stamp_ns': stamp, 'frame': frame, 'intrinsics': intrinsics, 'depth': depth,
            'source': source, 'prediction': prediction, 'sha256': hashlib.sha256(encoded).hexdigest()}


def read_pcd(path):
    """Memory-map the binary PCD written by our exporter, by named fields."""
    header = {}
    with path.open('rb') as source:
        for _ in range(64):
            line = source.readline(8193)
            if not line or len(line) > 8192:
                raise ValueError('Invalid PCD header')
            words = line.decode('ascii').strip().split()
            if not words or words[0].startswith('#'):
                continue
            header[words[0]] = words[1:]
            if words[0] == 'DATA':
                offset = source.tell()
                break
        else:
            raise ValueError('PCD header exceeds size limit')
    if header.get('DATA') != ['binary']:
        raise ValueError('Sensor evaluation requires the exported binary PCD')
    names, sizes, kinds = header['FIELDS'], header['SIZE'], header['TYPE']
    counts = header.get('COUNT', ['1'] * len(names))
    if len(set(names)) != len(names) or not len(names) == len(sizes) == len(kinds) == len(counts) or any(int(n) != 1 for n in counts):
        raise ValueError('Invalid PCD field schema')
    formats = {('F', '4'): '<f4', ('F', '8'): '<f8', ('U', '4'): '<u4', ('I', '4'): '<i4'}
    dtype = np.dtype([(name, formats[(kind, size)]) for name, size, kind in zip(names, sizes, kinds)])
    count = int(header['POINTS'][0])
    if not {'x', 'y', 'z'}.issubset(names) or count < 0 or path.stat().st_size != offset + count * dtype.itemsize:
        raise ValueError('Invalid PCD point count/payload')
    if count == 0:
        return np.empty(0, dtype=dtype)
    return np.memmap(path, dtype=dtype, mode='r', offset=offset, shape=(count,))


def sample_indices(size, maximum, rng):
    return np.sort(rng.choice(size, maximum, replace=False)) if size > maximum else np.arange(size)


def depth_statistics(reference, prediction):
    residual = prediction - reference
    absolute = np.abs(residual)
    return {'samples': len(reference), 'rmse_m': float(np.sqrt(np.mean(residual ** 2))),
            'mae_m': float(np.mean(absolute)), 'median_absolute_m': float(np.median(absolute)),
            'p95_absolute_m': float(np.percentile(absolute, 95)), 'bias_m': float(np.mean(residual)),
            'abs_rel': float(np.mean(absolute / reference)),
            'delta1': float(np.mean(np.maximum(prediction / reference, reference / prediction) < 1.25))}


def distance_statistics(distances):
    return {'samples': len(distances), 'mean_m': float(np.mean(distances)),
            'rmse_m': float(np.sqrt(np.mean(distances ** 2))), 'median_m': float(np.median(distances)),
            'p95_m': float(np.percentile(distances, 95)), 'max_m': float(np.max(distances))}


def cloud_distances(points, reference, thresholds, workers):
    forward = cKDTree(reference).query(points, workers=workers)[0]
    reverse = cKDTree(points).query(reference, workers=workers)[0]
    scores = []
    for threshold in thresholds:
        precision = float(np.mean(forward <= threshold))
        recall = float(np.mean(reverse <= threshold))
        scores.append({'threshold_m': threshold, 'precision': precision, 'recall': recall,
                       'f1': 2 * precision * recall / (precision + recall) if precision + recall else 0.})
    return {'map_to_reference': distance_statistics(forward), 'reference_to_map': distance_statistics(reverse),
            'chamfer_mean_m': float((np.mean(forward) + np.mean(reverse)) / 2),
            'thresholds': scores}, forward, reverse


def in_frustum(points, pose, camera, minimum, maximum):
    rotation = Rotation.from_quat(pose[4:8]).as_matrix()
    delta = points - pose[1:4]
    # Vectorized columns avoid repeated tiny, multithreaded BLAS launches.
    local = [delta[:, 0] * rotation[0, i] + delta[:, 1] * rotation[1, i] + delta[:, 2] * rotation[2, i] for i in range(3)]
    fx, fy, cx, cy, width, height = camera
    x, y, z = local
    epsilon = 1e-6  # Pixel tolerance for points exactly on a transformed image boundary.
    return ((z >= minimum) & (z <= maximum) & (fx*x >= (-cx-epsilon)*z) &
            (fx*x < (width-cx+epsilon)*z) & (fy*y >= (-cy-epsilon)*z) & (fy*y < (height-cy+epsilon)*z))


def evaluate_sensors(semantic, report, poses, options):
    started = time.monotonic()
    status = {'schema_version': 1, 'available': False, 'independent_ground_truth': False, 'held_out': False,
              'reference_used_in_fusion': True, 'reason': 'No retained observation cache',
              'sampling': dict(options), 'depth': {'available': False}, 'surface': {'available': False},
              'numerical_versions': {'numpy': np.__version__, 'scipy': scipy.__version__},
              'notes': ['Sensor agreement, not independent reconstruction accuracy.',
                        'The reference contains only projected measured pixels from sampled processed frames.',
                        'Map precision/recall depend on sparse reference coverage, viewpoint and voxel resolution.',
                        'No ICP, scale fitting or extra rigid alignment is applied.',
                        'Predictions are evaluated before mapping filters, after model metric conversion/range validity checks.']}
    report['sensor_agreement'] = status
    details = {'frames': []}
    revision_path = semantic/'revision.json'
    revision = json.loads(revision_path.read_text()) if revision_path.is_file() else {}
    # Resolve the recorded relative cache directory against the logical run root.
    semantic_root = semantic.parent.parent if semantic.parent.name == 'revisions' else semantic
    cache = semantic_root/revision.get('cache_relative_to_run', 'observations')
    index_path = cache/'index.jsonl'
    if not index_path.is_file():
        return details
    if poses is None or not len(poses):
        status['reason'] = 'No final exported camera poses for sensor reference placement'
        return details
    entries = [json.loads(line) for line in index_path.read_text().splitlines() if line.strip()]
    if not entries:
        return details
    if len(entries) != report['run'].get('cached_observations', len(entries)):
        raise ValueError('Observation index does not match the exported run')
    if any(int(b['stamp_ns']) <= int(a['stamp_ns']) for a, b in zip(entries, entries[1:])):
        raise ValueError('Non-increasing observation index timestamps')
    selected = np.unique(np.linspace(0, len(entries)-1, min(options['max_frames'], len(entries)), dtype=int))
    status['cache_index_sha256'] = hashlib.sha256(index_path.read_bytes()).hexdigest()
    status['cache_frames'] = len(entries)
    status['selected_frames'] = len(selected)
    status['coordinate_frame'] = revision.get('coordinate_frame')
    status['pose_revision'] = report['run'].get('pose_revision')
    status['pose_match_tolerance_s'] = 1e-6
    status['reference'] = 'projected LiDAR' if report.get('pipeline', {}).get('sequence') in (
        'construction_seq1', 'construction_seq2', 'stadtgarten_seq1', 'stadtgarten_seq2') else 'measured input depth (sensor unspecified)'
    model_path = semantic_root/'depth_model.yaml'
    model = yaml.safe_load(model_path.read_text()) if model_path.is_file() else {}
    model = model or {}
    minimum, maximum = float(model.get('min_depth', .1)), float(model.get('max_depth', 30.))
    if not math.isfinite(minimum) or not math.isfinite(maximum) or minimum < 0 or maximum <= minimum:
        raise ValueError('Invalid saved depth evaluation interval')
    status['depth_interval_m'] = [minimum, maximum]
    status['depth_interval_source'] = 'saved depth_model.yaml' if model_path.is_file() else 'evaluator fallback: 0.1 to 30 metres'
    rng = np.random.default_rng(options['seed'])
    status['sampling']['random_generator'] = type(rng.bit_generator).__name__
    measured, predicted, world_points, cameras = [], [], [], []
    sampled_reference = invalid_predictions = measured_available = frames_no_prediction = prediction_reference_samples = 0
    camera_frame = None
    for position, index in enumerate(selected):
        entry = entries[index]
        name = entry['file']
        if Path(name).name != name:
            raise ValueError('Observation filename must be relative to its cache directory')
        stamp = int(entry['stamp_ns'])
        seconds = stamp * 1e-9
        right = int(np.searchsorted(poses[:, 0], seconds))
        nearest = min({max(0, right-1), min(len(poses)-1, right)}, key=lambda i: abs(poses[i, 0]-seconds))
        if abs(poses[nearest, 0]-seconds) > 1e-6:
            raise ValueError(f'No final camera pose at cached observation {name}')
        record = read_observation(cache/name, stamp)
        if camera_frame is not None and record['frame'] != camera_frame:
            raise ValueError('Cached camera frame changed within the run')
        camera_frame = record['frame']
        depth, source = record['depth'], record['source']
        valid = ((source & 1) != 0) & np.isfinite(depth) & (depth > 0) & (depth >= minimum) & (depth <= maximum)
        pixels = np.flatnonzero(valid)
        measured_available += len(pixels)
        pixels = pixels[sample_indices(len(pixels), options['points_per_frame'], rng)]
        reference = depth.ravel()[pixels].astype(float)
        sampled_reference += len(reference)
        row = {'frame_index': int(index), 'stamp_ns': stamp, 'file': name,
               'record_sha256': record['sha256'], 'measured_pixels_available': int(np.count_nonzero(valid)),
               'measured_pixels_sampled': len(reference), 'valid_predictions': 0,
               'invalid_predictions': 0, 'prediction_available': record['prediction'] is not None}
        if record['prediction'] is not None:
            prediction_reference_samples += len(reference)
        if record['prediction'] is not None and len(reference):
            prediction = record['prediction'].ravel()[pixels].astype(float)
            valid_prediction = np.isfinite(prediction) & (prediction > 0)
            row['invalid_predictions'] = int(np.count_nonzero(~valid_prediction))
            invalid_predictions += row['invalid_predictions']
            if np.any(valid_prediction):
                measured.append(reference[valid_prediction])
                predicted.append(prediction[valid_prediction])
                row.update(depth_statistics(reference[valid_prediction], prediction[valid_prediction]))
                row['valid_predictions'] = int(np.count_nonzero(valid_prediction))
        elif record['prediction'] is None:
            frames_no_prediction += 1
        details['frames'].append(row)
        height, width = depth.shape
        fx, fy, cx, cy = record['intrinsics']
        v, u = np.divmod(pixels, width)
        camera_points = np.column_stack(((u-cx)*reference/fx, (v-cy)*reference/fy, reference))
        pose = poses[nearest]
        world_points.append(camera_points @ Rotation.from_quat(pose[4:8]).as_matrix().T + pose[1:4])
        cameras.append((pose, (fx, fy, cx, cy, width, height)))
        if position % 32 == 0:
            print(f'Sensor metrics: {position+1}/{len(selected)} cached observations', flush=True)
    status['measured_pixels_available'] = measured_available
    status['camera_frame'] = camera_frame
    status['measured_pixels_sampled'] = sampled_reference
    status['frames_without_prediction'] = frames_no_prediction
    if measured:
        reference = np.concatenate(measured)
        prediction = np.concatenate(predicted)
        status['depth'] = {'available': True, **depth_statistics(reference, prediction),
                           'invalid_predictions': invalid_predictions,
                           'measured_samples_with_prediction_field': prediction_reference_samples,
                           'valid_prediction_fraction': len(reference)/(len(reference)+invalid_predictions),
                           'aggregation': 'pooled valid sampled measured pixels; invalid predictions counted separately'}
        details['depth_reference'], details['depth_prediction'] = reference, prediction
    else:
        status['depth']['reason'] = 'No valid cached network predictions at sampled measured pixels'
        status['depth']['invalid_predictions'] = invalid_predictions
        status['depth']['measured_samples_with_prediction_field'] = prediction_reference_samples
        status['depth']['valid_prediction_fraction'] = 0. if prediction_reference_samples else None
    world_points = np.concatenate(world_points) if world_points else np.empty((0, 3))
    cloud = read_pcd(semantic/'map.pcd')
    if len(cloud) != report['run'].get('map_points', len(cloud)):
        raise ValueError('PCD point count does not match the exported run')
    with (semantic/'map.pcd').open('rb') as source:
        status['surface']['map_pcd_sha256'] = hashlib.file_digest(source, 'sha256').hexdigest()
    chosen = sample_indices(len(cloud), options['max_map_points'], rng)
    points = np.column_stack([cloud[axis][chosen] for axis in ('x', 'y', 'z')]).astype(float)
    provenance = cloud['depth_source'][chosen] if 'depth_source' in cloud.dtype.names else np.zeros(len(points), dtype='u4')
    finite = np.isfinite(points).all(axis=1)
    points, provenance = points[finite], provenance[finite]
    visible = np.zeros(len(points), dtype=bool)
    for pose, camera in cameras:
        visible |= in_frustum(points, pose, camera, minimum, maximum)
    status['surface'].update({'map_points_total': len(cloud), 'map_points_sampled': len(chosen),
                              'finite_map_points_sampled': len(points), 'map_points_in_evaluation_frusta': int(visible.sum()),
                              'reference_points': len(world_points), 'scope': 'union of sampled camera frusta within the saved depth interval; no occlusion filtering',
                              'distance': 'Euclidean nearest point; unsquared metres',
                              'threshold_rule': 'nearest-point distance <= threshold',
                              'chamfer_definition': '(mean(map-to-reference) + mean(reference-to-map)) / 2',
                              'reference_downsampling': 'bounded uniform pixel samples per selected frame; duplicate visits retained',
                              'map_downsampling': 'uniform point sample before frustum cropping',
                              'groups': {}})
    points, provenance = points[visible], provenance[visible]
    if len(points) and len(world_points):
        workers = min(8, os.cpu_count() or 1)
        groups = {'all': np.ones(len(points), dtype=bool), 'predicted_only': provenance == 2,
                  'measured_only': provenance == 1, 'mixed': provenance == 3}
        for name, selection in groups.items():
            if not np.any(selection):
                continue
            stats, forward, reverse = cloud_distances(points[selection], world_points, options['thresholds_m'], workers)
            status['surface']['groups'][name] = stats
            if name == 'all':
                details['map_distances'], details['reference_distances'] = forward, reverse
                details['map_points'] = points
            if name == 'predicted_only':
                details['predicted_surface_distances'] = forward
        status['surface']['available'] = True
    else:
        status['surface']['reason'] = 'No measured reference points or map samples in evaluated camera frusta'
    status['available'] = status['depth']['available'] or status['surface']['available']
    status['reason'] = None if status['available'] else 'No usable measured/predicted data'
    status['evaluation_seconds'] = time.monotonic()-started
    return details


def write_tables(status, details, destination):
    frames = details['frames']
    columns = ['frame_index', 'stamp_ns', 'file', 'record_sha256', 'measured_pixels_available',
               'measured_pixels_sampled', 'prediction_available', 'valid_predictions', 'invalid_predictions',
               'rmse_m', 'mae_m', 'median_absolute_m', 'p95_absolute_m', 'bias_m', 'abs_rel', 'delta1']
    with (destination/'depth_agreement.csv').open('w', newline='') as target:
        writer = csv.DictWriter(target, fieldnames=columns, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(frames)
    with (destination/'surface_agreement.csv').open('w', newline='') as target:
        columns = ['group', 'map_samples', 'reference_samples', 'threshold_m', 'precision', 'recall', 'f1', 'chamfer_mean_m']
        writer = csv.DictWriter(target, fieldnames=columns)
        writer.writeheader()
        for name, group in status['surface'].get('groups', {}).items():
            for score in group['thresholds']:
                writer.writerow({'group': name, 'map_samples': group['map_to_reference']['samples'],
                                 'reference_samples': group['reference_to_map']['samples'],
                                 'chamfer_mean_m': group['chamfer_mean_m'], **score})
    return ['depth_agreement.csv', 'surface_agreement.csv']


def plot_sensor_metrics(plt, status, details, save, unavailable):
    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    fig.suptitle('Predicted depth vs measured depth — sensor agreement')
    if status['depth']['available']:
        reference, prediction = details['depth_reference'], details['depth_prediction']
        absolute = np.abs(prediction-reference)
        density = axes[0, 0].hexbin(reference, prediction, gridsize=55, bins='log', mincnt=1, cmap='viridis')
        upper = max(float(reference.max()), float(prediction.max()))
        axes[0, 0].plot([0, upper], [0, upper], '--', color='#b44b38', lw=1)
        axes[0, 0].set_xlabel('Measured optical-axis depth [m]')
        axes[0, 0].set_ylabel('Predicted optical-axis depth [m]')
        fig.colorbar(density, ax=axes[0, 0], label='Sample count (log scale)')
        axes[0, 1].plot(np.sort(absolute), np.arange(1, len(absolute)+1)/len(absolute)*100)
        axes[0, 1].set_xlabel('Absolute depth error [m]')
        axes[0, 1].set_ylabel('Valid prediction samples [%]')
        frames = [row for row in details['frames'] if row.get('valid_predictions', 0)]
        elapsed = [(row['stamp_ns']-frames[0]['stamp_ns'])*1e-9 for row in frames]
        axes[1, 0].plot(elapsed, [row['rmse_m'] for row in frames], 'o-', ms=3, lw=1)
        axes[1, 0].set_xlabel('Sensor time since first evaluated frame [s]')
        axes[1, 0].set_ylabel('Per-frame depth RMSE [m]')
        stats = status['depth']
        axes[1, 1].set_axis_off()
        text = (f"Valid sampled predictions: {stats['samples']:,}\n"
                f"Invalid / out-of-range predictions: {stats['invalid_predictions']:,}\n"
                f"Valid prediction coverage: {stats['valid_prediction_fraction']:.1%}\n\n"
                f"RMSE: {stats['rmse_m']:.3f} m   MAE: {stats['mae_m']:.3f} m\n"
                f"Median absolute error: {stats['median_absolute_m']:.3f} m\n"
                f"95th percentile: {stats['p95_absolute_m']:.3f} m\n"
                f"Signed bias: {stats['bias_m']:.3f} m\n"
                f"AbsRel: {stats['abs_rel']:.3f}   delta1: {stats['delta1']:.1%}\n\n"
                f"Evaluated frames: {status['selected_frames']}/{status['cache_frames']}\n"
                f"Reference: {status['reference']}")
        axes[1, 1].text(.02, .96, text, va='top', transform=axes[1, 1].transAxes, fontsize=11, linespacing=1.5)
    else:
        for axis in axes.flat:
            unavailable(axis, status['depth'].get('reason', status['reason']))
    save(fig, 'depth_agreement', 'Before mapping filters; metric/range-valid predictions only, invalids counted separately. Sampled processed frames; not independent ground truth.')

    fig, axes = plt.subplots(2, 2, figsize=(13, 9))
    fig.suptitle('Reconstructed surface vs measured points — sensor agreement')
    surface = status['surface']
    if surface['available']:
        group = surface['groups']['all']
        fig.suptitle('Reconstructed surface vs measured points — sensor agreement\n'
                     f"Mean Chamfer: {group['chamfer_mean_m']:.3f} m; "
                     f"map samples: {group['map_to_reference']['samples']:,}; measured samples: {group['reference_to_map']['samples']:,}",
                     fontsize=14)
        for key, label in [('map_distances', 'Map to measured points'), ('reference_distances', 'Measured points to map'),
                           ('predicted_surface_distances', 'Predicted-only map to measured points')]:
            if key in details:
                values = np.sort(details[key])
                axes[0, 0].plot(values, np.arange(1, len(values)+1)/len(values)*100, label=label)
        axes[0, 0].set_xscale('symlog', linthresh=.01)
        axes[0, 0].set_xlabel('Nearest-point distance [m; linear below 1 cm]')
        axes[0, 0].set_ylabel('Evaluated samples [%]')
        axes[0, 0].legend(fontsize=8)
        scores = surface['groups']['all']['thresholds']
        thresholds = [score['threshold_m'] for score in scores]
        for metric, label in [('precision', 'Precision'), ('recall', 'Sampled-reference recall'), ('f1', 'F-score')]:
            axes[0, 1].plot(thresholds, [row[metric]*100 for row in scores], 'o-', label=label)
        axes[0, 1].set_xlabel('Distance threshold [m]')
        axes[0, 1].set_ylabel('Score [%]')
        axes[0, 1].set_ylim(0, 105)
        axes[0, 1].legend(fontsize=9)
        groups = list(surface['groups'])
        means = [surface['groups'][group]['map_to_reference']['mean_m'] for group in groups]
        bars = axes[1, 0].barh([name.replace('_', ' ') for name in groups], means, color='#1764ab')
        axes[1, 0].bar_label(bars, fmt='%.3f', padding=4)
        axes[1, 0].set_xlim(0, max([.001]+means)*1.2)
        axes[1, 0].set_xlabel('Mean map-to-reference distance [m]')
        axes[1, 0].set_title('Depth provenance; measured points also used in fusion')
        points, distances = details['map_points'], details['map_distances']
        sample = np.linspace(0, len(points)-1, min(len(points), 12000), dtype=int)
        limit = max(.001, float(np.percentile(distances, 95)))
        scatter = axes[1, 1].scatter(points[sample, 0], points[sample, 1], c=distances[sample], s=2, cmap='magma', vmin=0, vmax=limit, rasterized=True)
        axes[1, 1].set_xlabel('Exported map x [m]')
        axes[1, 1].set_ylabel('Exported map y [m]')
        axes[1, 1].set_aspect('equal', adjustable='datalim')
        fig.colorbar(scatter, ax=axes[1, 1], label='Map distance [m; colour capped at p95]', extend='max')
    else:
        for axis in axes.flat:
            unavailable(axis, surface.get('reason', status['reason']))
    save(fig, 'surface_agreement', 'Final corrected poses; no extra alignment. Sampled, sparse measured reference; no occlusion filtering. Precision/recall/F-score are agreement, not independent accuracy.')
