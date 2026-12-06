"""Validated dataset wiring shared by ROS launch and the Docker supervisor."""
from copy import deepcopy
import math
from pathlib import Path
import re
import yaml

INPUTS = {'rgb': 'rgb/image', 'depth': 'depth/image',
          'camera_info': 'camera_info', 'odometry': 'odometry'}
TF_TOPICS = {'tf': '/tf', 'tf_static': '/tf_static'}
CORRECTION_TOPICS = {'optimized_path': 'poses/optimized', 'correction_odometry': 'odometry'}
OUTPUTS = {'cloud': 'sfm/cloud', 'trajectory': 'sfm/trajectory',
           'map_graph': 'sfm/MapGraph', 'save_map': 'sfm/save_map',
           'labels': 'sfm/labels', 'overlay': 'sfm/overlay'}
OUTPUTS['progress'] = 'sfm/progress'
OUTPUTS['scene_graph'] = 'sfm/scene_graph'
OUTPUTS['scene_graph_markers'] = 'sfm/scene_graph_markers'
OUTPUTS['revision'] = 'sfm/revision'
OUTPUTS['apply_pose_graph'] = 'sfm/apply_pose_graph'


def _mapping(value, label):
    if not isinstance(value, dict):
        raise ValueError(f'{label} must be a mapping')
    return value


def _keys(value, allowed, label):
    unexpected = set(value) - set(allowed)
    if unexpected:
        raise ValueError(f'Unknown {label} fields: {sorted(unexpected)}')


def _numbers(value, size, label):
    if not isinstance(value, list) or len(value) != size:
        raise ValueError(f'{label} needs {size} numbers')
    if any(isinstance(v, bool) or not isinstance(v, (float, int)) or not math.isfinite(v)
           for v in value):
        raise ValueError(f'{label} must contain finite numbers')
    return [float(v) for v in value]


def load_profile(path):
    data = _mapping(yaml.safe_load(Path(path).read_text()), 'profile')
    _keys(data, ('schema_version', 'name', 'namespace', 'topics', 'outputs',
                 'static_transforms', 'mapper', 'adapters', 'playback_topics', 'finish_services'), 'profile')
    if type(data.get('schema_version')) is not int or data['schema_version'] != 1:
        raise ValueError('Expected schema_version: 1')
    result = deepcopy(data)
    namespace = result.setdefault('namespace', '')
    if not isinstance(namespace, str) or not re.fullmatch(r'/?(?:[A-Za-z_][\w]*/?)*', namespace):
        raise ValueError('Invalid ROS node namespace')
    result['namespace'] = '/' + namespace.strip('/') if namespace.strip('/') else ''
    for key, defaults in [('topics', {**INPUTS, **TF_TOPICS, **CORRECTION_TOPICS, 'alignment': 'depth/overlay', 'depth_gpu': 'depth/gpu'}), ('outputs', OUTPUTS)]:
        routes = _mapping(result.get(key, {}), key)
        _keys(routes, defaults, key)
        result[key] = {**defaults, **routes}
        if any(not isinstance(v, str) or not v or any(c.isspace() for c in v)
               for v in result[key].values()):
            raise ValueError(f'{key} must contain nonempty ROS topic/service names')
    transforms = result.setdefault('static_transforms', [])
    if not isinstance(transforms, list):
        raise ValueError('static_transforms must be a list')
    parents, names = {}, set()
    for edge in transforms:
        _mapping(edge, 'transform')
        _keys(edge, ('name', 'parent', 'child', 'translation', 'quaternion'), 'transform')
        name = edge.get('name')
        if not isinstance(name, str) or not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_]*', name) or name in names:
            raise ValueError('Transform names must be unique identifiers')
        names.add(name)
        for field in ('parent', 'child'):
            frame = edge.get(field)
            if not isinstance(frame, str) or not frame or frame.startswith('/') or any(c.isspace() for c in frame):
                raise ValueError('TF frame IDs need nonempty names without a leading slash or whitespace')
        if edge['parent'] == edge['child'] or edge['child'] in parents:
            raise ValueError('Each static child must have exactly one distinct parent')
        parents[edge['child']] = edge['parent']
        edge['translation'] = _numbers(edge.get('translation'), 3, 'translation in metres')
        edge['quaternion'] = _numbers(edge.get('quaternion'), 4, 'quaternion xyzw')
        if abs(math.sqrt(sum(v*v for v in edge['quaternion'])) - 1.0) > 1e-3:
            raise ValueError('Quaternion must have unit norm')
    for child in parents:
        visited = set()
        while child in parents:
            if child in visited:
                raise ValueError('Cycle in static TF tree')
            visited.add(child)
            child = parents[child]
    mapper = _mapping(result.setdefault('mapper', {}), 'mapper')
    if any(k.endswith('_topic') for k in mapper):
        raise ValueError('Use topics for dataset routing, not mapper *_topic parameters')
    adapters = result.setdefault('adapters', [])
    if not isinstance(adapters, list):
        raise ValueError('adapters must be a list')
    node_names = {'structure_from_motion', 'sfm_frames', 'sam_clip', 'depth_pro'}
    for adapter in adapters:
        _mapping(adapter, 'adapter')
        _keys(adapter, ('package', 'plugin', 'name', 'parameters', 'remappings'), 'adapter')
        for field in ('package', 'plugin', 'name'):
            if not isinstance(adapter.get(field), str) or not adapter[field]:
                raise ValueError(f'Adapter needs {field}')
        if adapter['name'] in node_names:
            raise ValueError('Component node names must be unique')
        node_names.add(adapter['name'])
        _mapping(adapter.setdefault('parameters', {}), 'adapter parameters')
        remaps = adapter.setdefault('remappings', [])
        if not isinstance(remaps, list) or any(not isinstance(p, list) or len(p) != 2 or
                                             any(not isinstance(v, str) or not v for v in p) for p in remaps):
            raise ValueError('Adapter remappings must be [source, target] pairs')
    playback_topics = result.setdefault('playback_topics', [])
    if not isinstance(playback_topics, list) or any(not isinstance(v, str) or not v for v in playback_topics):
        raise ValueError('playback_topics must be a list of nonempty topic names')
    services = result.setdefault('finish_services', [])
    if not isinstance(services, list):
        raise ValueError('finish_services must be a list')
    for service in services:
        _mapping(service, 'finish service')
        _keys(service, ('name', 'type', 'timeout'), 'finish service')
        if not isinstance(service.get('name'), str) or not service['name']:
            raise ValueError('finish service needs a name')
        if service.get('type') not in ('std_srvs/srv/Empty', 'std_srvs/srv/Trigger'):
            raise ValueError('Unsupported finish service type')
        timeout = service.setdefault('timeout', 30.)
        if isinstance(timeout, bool) or not isinstance(timeout, (float, int)) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('finish service timeout must be positive')
    return result


def resolve_name(profile, name):
    return name if name.startswith('/') else f"{profile['namespace']}/{name}"


def mapper_parameters(profile, params_file=None, overrides=None):
    parameters = {}
    if params_file:
        document = _mapping(yaml.safe_load(Path(params_file).read_text()), 'ROS parameters')
        matched = False
        for key in dict.fromkeys(['/**', 'structure_from_motion', '/structure_from_motion',
                                  f"{profile['namespace']}/structure_from_motion"]):
            if key in document:
                parameters.update(_mapping(document[key].get('ros__parameters'), 'ros__parameters'))
                matched = True
        if not matched:
            raise ValueError('Parameter file has no structure_from_motion or /** entry')
    parameters.update(profile['mapper'])
    parameters.update(overrides or {})
    return parameters


def component_plan(profile, params_file=None, overrides=None, use_sim_time=False):
    """Plain dictionaries allow launch and LoadNode to use identical wiring."""
    common = {'use_sim_time': bool(use_sim_time)}
    frame_params = dict(common)
    edges = profile['static_transforms']
    if edges:
        frame_params['transforms'] = [edge['name'] for edge in edges]
    for edge in edges:
        for field in ('parent', 'child', 'translation', 'quaternion'):
            frame_params[f"{edge['name']}.{field}"] = edge[field]
    tf_remaps = [[source, profile['topics'][key]] for key, source in TF_TOPICS.items()]
    plan = [dict(package='sfm_frames', plugin='sfm_frames::StaticTree', name='sfm_frames',
                 parameters=frame_params, remappings=tf_remaps)]
    for adapter in profile['adapters']:
        plan.append({**adapter, 'parameters': {**adapter['parameters'], **common}})
    mapper = mapper_parameters(profile, params_file, overrides)
    if mapper.get('use_gpu_depth',False):
        if not mapper.get('depth_bundle'):
            raise ValueError('GPU depth requires a prepared depth_bundle')
        plan.append(dict(package='sfm_perception',plugin='sfm_perception::DepthPro',name='depth_pro',
                         parameters={'bundle_path':mapper['depth_bundle'],**common},
                         remappings=[['rgb/image',profile['topics']['rgb']],
                                     ['camera_info',profile['topics']['camera_info']],
                                     ['depth/reference',profile['topics']['depth']],
                                     ['depth/gpu',profile['topics']['depth_gpu']]]))
    if mapper.get('use_gpu_semantics', False):
        if not mapper.get('semantic_bundle'):
            raise ValueError('GPU semantics requires a prepared semantic_bundle')
        plan.append(dict(package='sfm_perception', plugin='sfm_perception::SamClip', name='sam_clip',
                         parameters={'bundle_path': mapper['semantic_bundle'], 'use_gpu_depth':mapper.get('use_gpu_depth',False), **common},
                         remappings=[['rgb/image', profile['topics']['rgb']],['depth/gpu',profile['topics']['depth_gpu']]]))
    remappings = [[source, profile['topics'][key]] for key, source in INPUTS.items()]
    remappings += [['depth/gpu',profile['topics']['depth_gpu']]]
    remappings += [['poses/optimized',profile['topics']['optimized_path']],['poses/odometry',profile['topics']['correction_odometry']]]
    remappings += tf_remaps
    remappings += [[source, profile['outputs'][key]] for key, source in OUTPUTS.items()]
    plan.append(dict(package='sfm', plugin='sfm::SemanticSfm', name='structure_from_motion',
                     parameters={**mapper, **common},
                     remappings=remappings))
    return [{**component, 'namespace': profile['namespace']} for component in plan]
