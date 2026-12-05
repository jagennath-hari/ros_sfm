#!/usr/bin/env python3
"""Load profile components in one process, replay inputs, and export before shutdown."""
import argparse
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
import uuid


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
    raise RuntimeError('component container did not stop')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--bag')
    parser.add_argument('--params')
    parser.add_argument('--profile')
    parser.add_argument('--model')
    parser.add_argument('--output', required=True)
    parser.add_argument('--device', choices=('cpu', 'cuda'), default='cuda')
    parser.add_argument('--rate', type=float, default=0.5)
    args = parser.parse_args()
    if not math.isfinite(args.rate) or args.rate <= 0:
        parser.error('--rate must be positive and finite')
    for name in ('bag', 'params', 'profile', 'model'):
        path = getattr(args, name)
        if path and not Path(path).exists():
            parser.error(f'--{name} does not exist: {path}')
    if Path(args.output).exists():
        parser.error('--output already exists; select a fresh run directory')

    import rclpy
    from ament_index_python.packages import get_package_prefix, get_package_share_directory
    from composition_interfaces.srv import LoadNode
    from rclpy.parameter import Parameter
    from rclpy.signals import SignalHandlerOptions
    from sfm_bringup.profile import component_plan, load_profile, resolve_name
    from std_srvs.srv import Trigger

    profile_path = args.profile or str(Path(get_package_share_directory('sfm_bringup'),
                                           'profiles', 'generic_rgbd.yaml'))
    profile = load_profile(profile_path)
    overrides = {'device': args.device, 'output_dir': args.output}
    if args.model:
        overrides['model_path'] = args.model
    plan = component_plan(profile, args.params, overrides, use_sim_time=bool(args.bag))
    if args.device == 'cuda':
        import torch
        if not torch.cuda.is_available():
            raise RuntimeError('CUDA is unavailable. Check GPU passthrough, or use ./run.sh --cpu.')
        torch.zeros(1, device='cuda')
        print(f'Using GPU: {torch.cuda.get_device_name(0)}', flush=True)

    container = player = observer = save_client = None
    failure = None
    mapper_loaded = False
    interrupted = False

    def interrupt(_signum, _frame):
        nonlocal interrupted
        interrupted = True

    signal.signal(signal.SIGINT, interrupt)
    signal.signal(signal.SIGTERM, interrupt)
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)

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

    try:
        observer = rclpy.create_node(f'sfm_runner_{uuid.uuid4().hex[:8]}')
        container_name = f'sfm_container_{uuid.uuid4().hex[:8]}'
        executable = Path(get_package_prefix('rclcpp_components'), 'lib',
                          'rclcpp_components', 'component_container_mt')
        container = subprocess.Popen([str(executable), '--ros-args', '-r',
                                      f'__node:={container_name}'], start_new_session=True)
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
        print(f'Components loaded in /{container_name}; intra-process communication enabled.', flush=True)
        save_name = resolve_name(profile, profile['outputs']['save_map'])
        save_client = observer.create_client(Trigger, save_name)
        if args.bag and not interrupted:
            print('Mapper ready; starting bag playback.', flush=True)
            player = subprocess.Popen(['ros2', 'bag', 'play', args.bag, '--clock',
                                       '--rate', str(args.rate), '--disable-keyboard-controls'],
                                      start_new_session=True)
        while not interrupted:
            if container.poll() is not None:
                raise RuntimeError(f'component container stopped unexpectedly ({container.returncode})')
            if player is not None and player.poll() is not None:
                if player.returncode != 0:
                    raise RuntimeError(f'bag playback failed ({player.returncode})')
                end = time.monotonic() + 2
                while time.monotonic() < end and not interrupted:
                    rclpy.spin_once(observer, timeout_sec=0.1)
                break
            rclpy.spin_once(observer, timeout_sec=0.1)
    except Exception as error:
        failure = error
    finally:
        stop(player)
        if mapper_loaded and container is not None and container.poll() is None:
            try:
                if save_client is None or not save_client.wait_for_service(timeout_sec=5):
                    raise RuntimeError('Map export service unavailable')
                response = wait_response(save_client.call_async(Trigger.Request()), timeout=30,
                                         allow_interrupted=True)
                if not response.success:
                    raise RuntimeError('Map export failed; inspect rejected input frames')
            except Exception as error:
                if failure is None:
                    failure = error
        stop(container)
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
