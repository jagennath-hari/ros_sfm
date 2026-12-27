#!/usr/bin/env python3
"""Load profile components in one process, replay inputs, and export before shutdown."""
import argparse
import csv
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid
import json
import yaml
import tempfile


def stop(process):
    if process is None or process.poll() is not None:
        return
    for signum, timeout in [(signal.SIGINT, 20), (signal.SIGTERM, 5), (signal.SIGKILL, 5)]:
        try:
            os.killpg(process.pid, signum)
        except ProcessLookupError:
            return
        try:
            process.wait(timeout=timeout)
            return
        except subprocess.TimeoutExpired:
            continue
    raise RuntimeError(f'child process {process.pid} did not stop')


def verify_dataset_files(root):
    root = Path(root)
    required = ['semantic_map/map.pcd', 'semantic_map/run.json', 'semantic_map/trajectory.tum',
                'lidar_slam/map.pcd', 'lidar_slam/map_bundle.yaml', 'lidar_slam/trajectory_optimized.tum']
    missing = [name for name in required if not (root/name).is_file() or (root/name).stat().st_size == 0]
    if missing:
        raise RuntimeError('Required map/trajectory export missing or empty: '+', '.join(missing))
    graph = root/'lidar_slam'/'pose_graph.g2o'
    if not graph.is_file():
        raise RuntimeError('Required pose-graph export missing: lidar_slam/pose_graph.g2o')
    if graph.stat().st_size:
        return
    bundle = yaml.safe_load((root/'lidar_slam'/'map_bundle.yaml').read_text())
    rows = [line.split() for line in (root/'lidar_slam'/'trajectory_optimized.tum').read_text().splitlines()
            if line.strip() and not line.lstrip().startswith('#')]
    try:
        single_pose = len(rows) == 1 and len(rows[0]) == 8 and all(math.isfinite(float(v)) for v in rows[0])
        single_pose = single_pose and sum(float(v)**2 for v in rows[0][4:8]) > 1e-16
    except (ValueError, OverflowError):
        single_pose = False
    # g2o serializes active graph elements. A lone fixed submap has no active
    # edges/vertices to write, but its map and one-pose trajectory are valid.
    if not (isinstance(bundle, dict) and bundle.get('submap_count') == 1 and
            bundle.get('loop_edge_count') == 0 and single_pose):
        raise RuntimeError('Pose-graph export is empty for a run that is not a single-submap trajectory')
    print('Single SLAM submap: no active pose-graph edges; map and trajectory exported.', flush=True)


def main():
    from sfm_bringup.datasets import RTK_DATASETS, rtk_dataset
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag')
    parser.add_argument('--params')
    parser.add_argument('--profile')
    parser.add_argument('--model')
    parser.add_argument('--semantics', choices=('baseline', 'sam3-siglip2', 'sam3-clip'), default='baseline')
    parser.add_argument('--depth-source',choices=('auto','input','depthpro2'),default='auto')
    parser.add_argument('--depth-config',default='/opt/sfm-models/depth.yaml')
    parser.add_argument('--semantic-config', default='/opt/sfm-models/automatic.yaml')
    parser.add_argument('--dataset', choices=tuple(RTK_DATASETS))
    parser.add_argument('--calibration')
    parser.add_argument('--viz', action='store_true', help='Open RViz2 when the first map is available')
    parser.add_argument('--output', required=True)
    parser.add_argument('--device', choices=('cpu', 'cuda'), default='cuda')
    parser.add_argument('--rate', type=float, default=1.0)
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        parser.error('--rate must be positive and finite')
    if args.viz and not os.environ.get('DISPLAY'):
        parser.error('--viz requires an X11/XWayland DISPLAY; use run.sh from your desktop session')
    for name in ('bag', 'params', 'profile', 'model', 'calibration'):
        path = getattr(args, name)
        if path and not Path(path).exists():
            parser.error(f'--{name} does not exist: {path}')
    if Path(args.output).exists():
        parser.error('--output already exists; select a fresh run directory')
    if args.semantics=='sam3-clip':args.semantics='sam3-siglip2'
    if args.depth_source=='auto':
        args.depth_source='depthpro2' if args.device=='cuda' and args.dataset and args.semantics=='sam3-siglip2' else 'input'
    depth_bundle=None
    if args.depth_source=='depthpro2':
        if args.device!='cuda':parser.error('Depth Pro 2 TensorRT requires CUDA')
        with tempfile.TemporaryDirectory(prefix='sfm-depth-prepare-') as temporary:
            result=Path(temporary)/'bundle-path'
            subprocess.run(['sfm-prepare-depth','--config',args.depth_config,'--cache','/models/cache','--result',str(result)],check=True)
            depth_bundle=result.read_text().strip()
    bundle = None
    if args.semantics == 'sam3-siglip2':
        if args.device != 'cuda' or args.model:
            parser.error('SAM 3 / SigLIP 2 requires CUDA, without --model')
        with tempfile.TemporaryDirectory(prefix='sfm-model-prepare-') as temporary:
            result = Path(temporary)/'bundle-path'
            subprocess.run(['sfm-prepare-models', '--config', args.semantic_config,
                            '--cache', '/models/cache', '--result', str(result)], check=True)
            bundle = result.read_text().strip()

    import rclpy
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from composition_interfaces.srv import LoadNode
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from rclpy.utilities import get_rmw_implementation_identifier
    from sfm_bringup.profile import component_plan, load_profile, resolve_name
    from std_srvs.srv import Trigger

    playback = None
    live_dataset = bool(args.dataset)
    if live_dataset:
        if args.profile or not args.calibration or not args.bag:
            parser.error('--dataset needs --calibration and --bag, without --profile')
        from sfm_bringup.rtk_slam import (
            CALIBRATION_REVISION, DATASET_REVISION, build_profile, playback_view)
        root = Path(args.output)
        (root/'lidar_slam').mkdir(parents=True)
        profile_path = root/'profile.yaml'
        profile_path.write_text(yaml.safe_dump(build_profile(args.calibration, root,dense_depth=bool(depth_bundle),dataset=args.dataset), sort_keys=False))
        bag_view, playback = playback_view(args.bag)
        args.bag = str(bag_view)
        semantic_output = root/'semantic_map'
        print('Live pipeline: RKO-LIO + graph SLAM + RGB-D projection + semantic mapping', flush=True)
        print('Recording: '+rtk_dataset(args.dataset)['title'],flush=True)
        print('Optimized poses rebuild RGB/semantic geometry and region associations from cached observations.', flush=True)
    else:
        semantic_output = Path(args.output)
    profile_path = profile_path if live_dataset else args.profile or str(Path(get_package_share_directory('sfm_bringup'),
                                           'profiles', 'generic_rgbd.yaml'))
    profile = load_profile(profile_path)
    overrides = {'device': args.device, 'output_dir': str(semantic_output)}
    if args.model:
        overrides['model_path'] = args.model
    if bundle:
        overrides.update(use_gpu_semantics=True, semantic_bundle=bundle)
    if depth_bundle:overrides.update(use_gpu_depth=True,depth_bundle=depth_bundle)
    plan = component_plan(profile, args.params, overrides, use_sim_time=bool(args.bag))
    # Match the viewer to effective component settings, including parameter-file
    # overrides, rather than only the settings originally present in the profile.
    for backend in ('use_gpu_depth', 'use_gpu_semantics', 'enable_pose_correction'):
        profile['mapper'][backend] = plan[-1]['parameters'].get(backend, False)
    if args.device == 'cuda':
        import torch
        if not torch.cuda.is_available():
            raise RuntimeError('CUDA is unavailable. Check GPU passthrough, or use ./run.sh --cpu.')
        torch.zeros(1, device='cuda')
        print(f'Using GPU: {torch.cuda.get_device_name(0)}', flush=True)

    container = player = observer = save_client = rviz = semantic_stop_client = None
    depth_stop_client=None
    optimized_path = [None]
    optimized_events = [0]
    final_pose_revision = [None]
    optimized_subscription = None
    rviz_subscription = None
    rviz_frame = None
    rviz_tracked_frame = None
    failure = None
    mapper_loaded = False
    interrupted = False
    last_pose_activity = [time.monotonic()]
    components_loaded = False
    playback_completed = False
    exported = False
    performance = None
    mapping_events = [0]

    def interrupt(_signum, _frame):
        nonlocal interrupted
        interrupted = True

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    rmw_implementation = get_rmw_implementation_identifier()
    print(f'ROS middleware: {rmw_implementation}', flush=True)

    def wait_response(future, timeout=120, allow_interrupted=False):
        deadline = time.monotonic() + timeout
        while not future.done():
            if interrupted and not allow_interrupted:
                raise RuntimeError('Stopped during component startup')
            if container.poll() is not None:
                raise RuntimeError(f'component container stopped ({container.returncode})')
            if time.monotonic() >= deadline:
                raise RuntimeError('Timed out waiting for component service')
            rclpy.spin_once(observer, timeout_sec=0.1)
        return future.result()

    def drain_inputs():
        # Online odometry runs on an upstream worker thread. Allow it and the
        # projection adapter to settle after playback, including on Ctrl-C.
        deadline = time.monotonic() + (120 if live_dataset else 2)
        last_pose_activity[0] = time.monotonic()
        while time.monotonic() < deadline:
            if container.poll() is not None:
                raise RuntimeError(f'component container stopped ({container.returncode})')
            rclpy.spin_once(observer, timeout_sec=0.1)
            if live_dataset and time.monotonic() - last_pose_activity[0] >= 3:
                return
        if live_dataset:
            raise RuntimeError('Live inputs did not settle after playback; lower --rate')

    def open_rviz():
        nonlocal rviz, rviz_subscription
        if not args.viz or rviz is not None or rviz_frame is None or rviz_tracked_frame is None:
            return
        from sfm_bringup.visualization import write_rviz_config
        # The mapper creates its fresh output directory during component load.
        # Read the world and tracked body frames from the mapper's actual inputs/outputs.
        config = write_rviz_config(profile, semantic_output/'view.rviz', rviz_frame,
                                   rviz_tracked_frame)
        observer.destroy_subscription(rviz_subscription)
        rviz_subscription = None
        executable = Path(get_package_prefix('rviz2'), 'lib', 'rviz2', 'rviz2')
        command = [str(executable), '-d', str(config), '--ros-args',
                   '-r', f'__node:=sfm_viewer_{uuid.uuid4().hex[:8]}',
                   '-p', f'use_sim_time:={str(bool(args.bag)).lower()}']
        for key in ('tf', 'tf_static'):
            command += ['-r', f"/{key}:={resolve_name(profile, profile['topics'][key])}"]
        rviz = subprocess.Popen(command, start_new_session=True)
        print(f'Opening RViz2 in {rviz_frame}, following {rviz_tracked_frame}; configuration: {config}', flush=True)

    def check_rviz():
        if rviz is not None and rviz.poll() is not None and rviz.returncode != 0:
            raise RuntimeError(f'RViz2 exited ({rviz.returncode}); check display/OpenGL access or use --headless')

    def write_pipeline():
        if not live_dataset:
            return
        root = Path(args.output)
        revision = Path('/opt/lidar_slam/share/integration/revision').read_text().strip()
        semantic_report=json.loads((root/'semantic_map'/'run.json').read_text())
        (root/'pipeline.json').write_text(json.dumps({
            'dataset': args.dataset, 'lidar_slam_revision': revision, 'playback_rate': args.rate,
            'trial': rtk_dataset(args.dataset)['trial'], 'sequence': rtk_dataset(args.dataset)['sequence'],
            'rmw_implementation': rmw_implementation,
            'dataset_revision': DATASET_REVISION, 'calibration_revision': CALIBRATION_REVISION,
            'mode': 'concurrent_live', 'semantic_pose_source': '/rko_lio/odometry',
            'optimized_pose_source': resolve_name(profile,profile['topics']['optimized_path']),
            'semantic_history_rebuilt_after_loop_closure': semantic_report.get('reconstruction_rebuilds',0)>0,
            'map_revision': semantic_report.get('map_revision'), 'pose_revision': semantic_report.get('pose_revision'),
            'segmentation_model_supplied': bool(args.model or bundle),
            'semantics': args.semantics, 'semantic_bundle': bundle,
            'depth_source': args.depth_source,'depth_bundle':depth_bundle,
            'visualization_requested': args.viz,
            'interrupted': interrupted and not playback_completed, 'completed': playback_completed,
        }, indent=2) + '\n')

    def verify_dataset_exports():
        root = Path(args.output)
        verify_dataset_files(root)
        if depth_bundle:
            depth_report=json.loads((root/'semantic_map'/'run.json').read_text())
            if not depth_report.get('gpu_depth_enabled') or not (root/'semantic_map'/'depth_model.yaml').is_file():
                raise RuntimeError('Depth Pro 2 map/export contract missing')
        if bundle:
            semantic = root/'semantic_map'
            report = json.loads((semantic/'run.json').read_text())
            if not report.get('gpu_semantics_enabled') or report.get('embedding_dim') != yaml.safe_load((Path(bundle)/'manifest.yaml').read_text())['embedding_dim']:
                raise RuntimeError('The semantic export did not use the requested GPU backend')
            expected = {'region_features.f32': report['feature_rows']*report['embedding_dim']*4}
            expected['object_features.f32']=report['scene_objects']*report['embedding_dim']*4
            for name, size in expected.items():
                if not (semantic/name).is_file() or (semantic/name).stat().st_size != size:
                    raise RuntimeError(f'Semantic export size mismatch: {name}')
            if not (semantic/'semantic_model.yaml').is_file() or not (semantic/'features.yaml').is_file():
                raise RuntimeError('Semantic model/class manifest missing from export')
            scene=json.loads((semantic/'scene_graph.json').read_text())
            if scene.get('schema_version')!=1 or len(scene.get('regions',[]))!=report.get('scene_regions') or not (semantic/'fusion.yaml').is_file():
                raise RuntimeError('Scene graph/fusion export contract missing')
            if len(scene.get('objects',[]))!=report.get('scene_objects') or len(scene.get('object_relations',[]))!=report.get('object_relations'):
                raise RuntimeError('Object graph export contract missing')
            members={region['region_id']:region['object_id'] for region in scene['regions']}
            if any(not obj['region_ids'] or obj['feature_id']!=i+1 or any(members.get(region)!=obj['object_id'] for region in obj['region_ids']) for i,obj in enumerate(scene['objects'])):
                raise RuntimeError('Object membership/feature references are inconsistent')
            revision=json.loads((semantic/'revision.json').read_text())
            if (revision['map_revision']!=report['map_revision'] or revision['pose_revision']!=report['pose_revision'] or
                scene['map_revision']!=revision['map_revision'] or scene['pose_revision']!=revision['pose_revision']):
                raise RuntimeError('Map, scene graph and reconstruction revisions disagree')
            if profile['mapper'].get('enable_pose_correction',False) and (not report.get('pose_revision') or not report.get('reconstruction_rebuilds')):
                raise RuntimeError('Final optimized poses were not incorporated into the semantic map')
            if final_pose_revision[0] is not None and report['pose_revision']!=final_pose_revision[0]:
                raise RuntimeError('Exported semantic map does not match the final SLAM pose revision')

    try:
        observer = rclpy.create_node(f'sfm_runner_{uuid.uuid4().hex[:8]}')
        if profile['mapper'].get('enable_pose_correction',False):
            from nav_msgs.msg import Path as RosPath
            from rclpy.qos import QoSProfile,ReliabilityPolicy
            def optimized_received(message):
                if message.poses:
                    optimized_path[0]=message
                    optimized_events[0]+=1
            optimized_subscription=observer.create_subscription(RosPath,resolve_name(profile,profile['topics']['optimized_path']),optimized_received,
                QoSProfile(depth=2,reliability=ReliabilityPolicy.RELIABLE))
        container_name = f'sfm_container_{uuid.uuid4().hex[:8]}'
        executable = Path(get_package_prefix('rclcpp_components'), 'lib',
                          'rclcpp_components', 'component_container_mt')
        container = subprocess.Popen([str(executable), '--ros-args', '-r',
                                      f'__node:={container_name}'], start_new_session=True)
        if live_dataset or args.viz:
            from nav_msgs.msg import Odometry
            from rclpy.qos import qos_profile_sensor_data
            def projection_progress(message):
                nonlocal rviz_tracked_frame
                last_pose_activity[0] = time.monotonic()
                if message.child_frame_id and rviz_tracked_frame is None:
                    rviz_tracked_frame = message.child_frame_id
            projection_observer = observer.create_subscription(
                Odometry, resolve_name(profile, profile['topics']['odometry']),
                projection_progress, qos_profile_sensor_data)
        if live_dataset:
            def pose_progress(_message):
                last_pose_activity[0] = time.monotonic()
            pose_observer = observer.create_subscription(Odometry, '/rko_lio/odometry',
                                                          pose_progress, qos_profile_sensor_data)
        loader = observer.create_client(LoadNode, f'/{container_name}/_container/load_node')
        deadline = time.monotonic() + 120
        while not loader.wait_for_service(timeout_sec=0.1):
            if interrupted or container.poll() is not None or time.monotonic() >= deadline:
                raise RuntimeError('Component container did not become ready')
        for component in plan:
            request = LoadNode.Request()
            request.package_name, request.plugin_name = component['package'], component['plugin']
            request.node_name, request.node_namespace = component['name'], component['namespace']
            request.parameters = [Parameter(name, value=value).to_parameter_msg()
                                  for name, value in component['parameters'].items()]
            request.remap_rules = [f'{source}:={target}' for source, target in component['remappings']]
            request.extra_arguments = [Parameter('use_intra_process_comms', value=True).to_parameter_msg()]
            response = wait_response(loader.call_async(request))
            if not response.success:
                raise RuntimeError(f"Cannot load {component['plugin']}: {response.error_message}")
            if component['plugin'] == 'sfm::SemanticSfm':
                mapper_loaded = True
        components_loaded = True
        from std_msgs.msg import Header
        performance = (Path(args.output)/'performance.csv').open('w', newline='')
        progress_writer = csv.writer(performance)
        progress_writer.writerow(['wall_seconds', 'sensor_timestamp', 'event_count'])
        progress_start = time.monotonic()
        def mapping_progress(message):
            last_pose_activity[0] = time.monotonic()
            if performance is not None and not performance.closed:
                mapping_events[0] += 1
                stamp=message.stamp.sec+message.stamp.nanosec*1e-9
                progress_writer.writerow([f'{time.monotonic()-progress_start:.9f}', f'{stamp:.9f}', mapping_events[0]])
        semantic_progress = observer.create_subscription(
            Header, resolve_name(profile, profile['outputs']['progress']), mapping_progress, 10)
        if bundle:
            semantic_stop_client = observer.create_client(Trigger, resolve_name(profile, 'semantics/stop'))
        if depth_bundle:
            depth_stop_client=observer.create_client(Trigger,resolve_name(profile,'depth/stop'))
        print(f'Components loaded in /{container_name}; intra-process communication enabled.', flush=True)
        save_name = resolve_name(profile, profile['outputs']['save_map'])
        save_client = observer.create_client(Trigger, save_name)
        if args.viz:
            from sensor_msgs.msg import PointCloud2
            from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
            def first_map(message):
                nonlocal rviz_frame
                if message.header.frame_id:
                    rviz_frame = message.header.frame_id
            rviz_subscription = observer.create_subscription(
                PointCloud2, resolve_name(profile, profile['outputs']['cloud']), first_map,
                QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                           durability=DurabilityPolicy.TRANSIENT_LOCAL))
            print('RViz2 will open when the first map and platform pose arrive.', flush=True)
        if args.bag and not interrupted:
            print('Mapper ready; starting bag playback.', flush=True)
            player_command = ['ros2', 'bag', 'play', args.bag, '--clock',
                              '--rate', str(args.rate), '--disable-keyboard-controls']
            if profile['playback_topics']:
                player_command += ['--topics', *profile['playback_topics']]
            player = subprocess.Popen(player_command, start_new_session=True)
        while not interrupted:
            if container.poll() is not None:
                raise RuntimeError(f'component container stopped unexpectedly ({container.returncode})')
            open_rviz()
            check_rviz()
            if player is not None and player.poll() is not None:
                if player.returncode != 0:
                    raise RuntimeError(f'bag playback failed ({player.returncode})')
                playback_completed = True
                break
            if rviz is not None and rviz.poll() is not None:
                print('RViz2 closed; stopping playback and exporting maps.', flush=True)
                interrupted = True
                break
            rclpy.spin_once(observer, timeout_sec=0.1)
    except Exception as error:
        failure = error
    finally:
        stop(player)
        if components_loaded and container is not None and container.poll() is None:
            try:
                drain_inputs()
                if depth_stop_client is not None:
                    if not depth_stop_client.wait_for_service(timeout_sec=5):raise RuntimeError('Depth stop service unavailable')
                    response=wait_response(depth_stop_client.call_async(Trigger.Request()),timeout=300,allow_interrupted=True)
                    if not response.success:raise RuntimeError('Depth inference did not stop cleanly')
                    drain_inputs()
                if semantic_stop_client is not None:
                    if not semantic_stop_client.wait_for_service(timeout_sec=5):
                        raise RuntimeError('Semantic inference stop service unavailable')
                    response = wait_response(semantic_stop_client.call_async(Trigger.Request()),
                                             timeout=300, allow_interrupted=True)
                    if not response.success:
                        raise RuntimeError('Semantic inference did not stop cleanly')
                    drain_inputs()
            except Exception as error:
                if failure is None:
                    failure = error
        optimization_before_finish=optimized_events[0]
        if container is not None and container.poll() is None:
            from std_srvs.srv import Empty
            for spec in profile['finish_services']:
                try:
                    service_type = Empty if spec['type'] == 'std_srvs/srv/Empty' else Trigger
                    client = observer.create_client(service_type, resolve_name(profile, spec['name']))
                    if not client.wait_for_service(timeout_sec=5):
                        raise RuntimeError(f"Export service unavailable: {spec['name']}")
                    response = wait_response(client.call_async(service_type.Request()),
                                             timeout=spec['timeout'], allow_interrupted=True)
                    if service_type is Trigger and not response.success:
                        raise RuntimeError(f"Export service failed: {spec['name']}")
                except Exception as error:
                    if failure is None:
                        failure = error
        if mapper_loaded and container is not None and container.poll() is None and profile['mapper'].get('enable_pose_correction',False):
            try:
                if live_dataset or profile['finish_services']:
                    deadline=time.monotonic()+(15 if live_dataset else 2)
                    while optimized_events[0]<=optimization_before_finish and time.monotonic()<deadline:
                        rclpy.spin_once(observer,timeout_sec=.1)
                    if live_dataset and optimized_events[0]<=optimization_before_finish:
                        raise RuntimeError('The SLAM final save did not publish an optimized trajectory')
                if optimized_path[0] is not None:
                    from sfm.srv import ApplyPoseGraph
                    client=observer.create_client(ApplyPoseGraph,resolve_name(profile,profile['outputs']['apply_pose_graph']))
                    if not client.wait_for_service(timeout_sec=5):raise RuntimeError('Correction handoff service unavailable')
                    request=ApplyPoseGraph.Request();request.path=optimized_path[0];request.freeze=True
                    response=wait_response(client.call_async(request),timeout=30,allow_interrupted=True)
                    if not response.success:raise RuntimeError('Final optimized trajectory rejected: '+response.message)
                    final_pose_revision[0]=response.pose_revision
                    print(f'Final pose revision {response.pose_revision} accepted; waiting for consistent map/scene export.',flush=True)
            except Exception as error:
                if failure is None:failure=error
        if mapper_loaded and container is not None and container.poll() is None:
            try:
                if save_client is None or not save_client.wait_for_service(timeout_sec=5):
                    raise RuntimeError('Map export service unavailable')
                response = wait_response(save_client.call_async(Trigger.Request()), timeout=1800,
                                         allow_interrupted=True)
                if not response.success:
                    raise RuntimeError('Map export failed; inspect rejected input frames')
                exported = True
            except Exception as error:
                if failure is None:
                    failure = error
        if failure is None and live_dataset:
            try:
                verify_dataset_exports()
            except Exception as error:
                failure = error
        if performance is not None:
            performance.flush()
            performance.close()
        if failure is None and not interrupted and playback_completed:
            try:
                open_rviz()
                if rviz is not None and rviz.poll() is None:
                    print('Playback finished; maps exported. Close RViz2 or press Ctrl-C to generate plots and exit.', flush=True)
                    while not interrupted and rviz.poll() is None:
                        if container.poll() is not None:
                            raise RuntimeError(f'component container stopped ({container.returncode})')
                        rclpy.spin_once(observer, timeout_sec=0.1)
                check_rviz()
            except Exception as error:
                failure = error
        stop(rviz)
        stop(container)
        if exported:
            try:
                write_pipeline()
                print('Generating Matplotlib plots and checkpoint metrics from saved exports...', flush=True)
                subprocess.run(['sfm-plot-results', '--run', args.output], check=True,
                               timeout=180, start_new_session=True)
            except Exception as error:
                print(f'Plot/report generation failed; saved map files are preserved: {error}', file=sys.stderr, flush=True)
                if failure is None:
                    failure = error
        if playback is not None:
            playback.cleanup()
        if observer is not None:
            observer.destroy_node()
        rclpy.shutdown()
    if failure is not None:
        raise failure
    if container.returncode != 0:
        raise RuntimeError(f'component container failed ({container.returncode})')
    print(f'Run saved to {args.output}', flush=True)
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        print(f'sfm-run: {error}', file=sys.stderr)
        sys.exit(1)
