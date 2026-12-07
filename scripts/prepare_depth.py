#!/usr/bin/env python3
"""Prepare a verified, GPU-specific Depth Pro 2 causal FP16 engine before ROS starts."""
import argparse
import fcntl
import importlib.machinery
import importlib.util
import inspect
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import urllib.request

# Reuse the existing cache and TensorRT builder without changing its semantic
# exporter identity or invalidating the working SAM/CLIP cache.
helper = Path(__file__).with_name('prepare_models.py')
if not helper.exists():
    helper = Path(__file__).with_name('sfm-prepare-models')
loader = importlib.machinery.SourceFileLoader('sfm_model_tools', str(helper))
spec = importlib.util.spec_from_loader(loader.name, loader)
common = importlib.util.module_from_spec(spec)
loader.exec_module(common)
SOURCE_REVISION = 'aa389cbb0b74341664ed663a0966c859905cd6c0'
CHECKPOINT_ROOT = 'https://ml-site.cdn-apple.com/models/depth-pro-2/'
CHECKPOINTS = {
    'depthpro2-s': {'name': 'depthpro2-s-bgcc6f8bg3.pt', 'download_mb': 97,
                   'sha256': '23ce46c7b39678e2e9d6983fbcfa2366e0f691ffedc300f6cb3efa082f2fc590'},
    'depthpro2-b': {'name': 'depthpro2-b-xb7m9egktw.pt', 'download_mb': 386,
                   'sha256': '172a7bf6c3e2078a31b56f47148f861e25961f5bb0247b999fd7bad9f1036aae'},
}
DEFAULTS = {'model': 'depthpro2-s', 'width': 800, 'height': 600, 'window': 4,
            'use_sparse_reference': True, 'predicted_weight': .25,
            'min_depth': .1, 'max_depth': 30., 'max_time_gap': 1.0}


def configuration(path):
    import math
    import yaml
    supplied = yaml.safe_load(Path(path).read_text())
    if not isinstance(supplied, dict) or set(supplied)-set(DEFAULTS):
        raise ValueError('Expected Depth Pro 2 architecture and runtime settings')
    config = {**DEFAULTS, **supplied}
    if not isinstance(config['model'], str) or config['model'] not in CHECKPOINTS:
        raise ValueError('Supported Depth Pro 2 checkpoints: depthpro2-s, depthpro2-b')
    for name, low, high in [('width', 64, 1920), ('height', 64, 1920), ('window', 1, 8)]:
        if type(config[name]) is not int or not low <= config[name] <= high:
            raise ValueError(f'{name} must be an integer in {low}..{high}')
    if type(config['use_sparse_reference']) is not bool:
        raise ValueError('use_sparse_reference must be a boolean')
    for name in ('predicted_weight', 'min_depth', 'max_depth', 'max_time_gap'):
        value = config[name]
        if isinstance(value, bool) or not isinstance(value, (int, float)) or not math.isfinite(value) or value <= 0:
            raise ValueError(f'{name} must be positive and finite')
    if config['predicted_weight'] > 1 or config['min_depth'] >= config['max_depth']:
        raise ValueError('Invalid prediction weight or depth interval')
    return config


def identity(config):
    return {'schema_version': 1, 'source_revision': SOURCE_REVISION,
            'checkpoint_sha256': CHECKPOINTS[config['model']]['sha256'], 'precision': 'fp16',
            'architecture': {n: config[n] for n in ('model', 'width', 'height', 'window')},
            'preparer_sha256': common.digest(__file__),
            'exporter_sha256': common.digest(Path(__file__).with_name('depth_export.py')),
            # Depth uses only cache utilities from the semantic preparer.
            # Changing its region encoder must not invalidate depth assets.
            'builder_sha256': hashlib.sha256(''.join(inspect.getsource(getattr(common,name))
                for name in ('digest','key','valid','write_manifest')).encode()).hexdigest(),
            'packages': {n: importlib.metadata.version(n) for n in ('torch', 'timm', 'onnx', 'onnxruntime')}}


def checkpoint(cache, model):
    weights = CHECKPOINTS[model]
    target = cache/'checkpoints'/weights['name']
    target.parent.mkdir(parents=True, exist_ok=True)
    if target.is_file() and common.digest(target) == weights['sha256']:
        print(f'Reusing verified public {model} checkpoint.', flush=True)
        return target
    partial = target.with_suffix('.pt.part')
    if partial.is_file() and common.digest(partial) == weights['sha256']:
        os.replace(partial, target)
        print(f'Reusing verified completed {model} download.', flush=True)
        return target
    offset = partial.stat().st_size if partial.exists() else 0
    headers = {'Range': f'bytes={offset}-'} if offset else {}
    print(f"Downloading Apple {model} ({weights['download_mb']} MB); no HF token is needed.", flush=True)
    with urllib.request.urlopen(urllib.request.Request(CHECKPOINT_ROOT+weights['name'], headers=headers), timeout=120) as response:
        resume = offset and response.status == 206 and response.headers.get('Content-Range', '').startswith(f'bytes {offset}-')
        with partial.open('ab' if resume else 'wb') as output:
            shutil.copyfileobj(response, output, length=8*1024*1024)
    if common.digest(partial) != weights['sha256']:
        partial.unlink()
        raise RuntimeError('Depth Pro 2 checkpoint SHA-256 mismatch; retry to download a fresh copy')
    os.replace(partial, target)
    return target


def convert(directory):
    import gc
    import numpy as np
    import onnx
    from onnx import helper, numpy_helper
    from onnxruntime.transformers.float16 import convert_float_to_float16, DEFAULT_OP_BLOCK_LIST
    from onnxruntime.transformers.onnx_model import OnnxModel
    graph = onnx.load(str(directory/'depth.fp32.onnx'), load_external_data=True)
    graph = onnx.shape_inference.infer_shapes(graph)
    shapes = {v.name: v.type.tensor_type.shape for v in graph.graph.value_info}
    nodes, protected = [], []
    for node in graph.graph.node:
        if node.op_type != 'Attention':
            nodes.append(node)
            continue
        shape = shapes.get(node.input[0])
        if (shape is None or len(shape.dim) != 4 or shape.dim[-1].dim_value <= 0
                or len(node.input) not in (3, 4) or len(node.output) != 1 or node.attribute):
            raise RuntimeError('Expected the exported static, noncausal 4-D attention operation')
        # TRT's fused half attention loses accuracy on this checkpoint. Keep
        # attention arithmetic FP32 while projections/convolutions remain FP16.
        prefix = node.name + '/fp32_attention/'
        def add(op, inputs, output, **attributes):
            name = prefix + output
            nodes.append(helper.make_node(op, inputs, [name], name=name, **attributes))
            protected.append(name)
            return name
        scale = np.array(shape.dim[-1].dim_value ** -.5, dtype=np.float32)
        graph.graph.initializer.append(numpy_helper.from_array(scale, prefix+'scale'))
        query = add('Mul', [node.input[0], prefix+'scale'], 'scaled_query')
        key = add('Transpose', [node.input[1]], 'transposed_key', perm=[0, 1, 3, 2])
        logits = add('MatMul', [query, key], 'logits')
        if len(node.input) == 4:
            logits = add('Add', [logits, node.input[3]], 'masked_logits')
        probability = add('Softmax', [logits], 'probability', axis=-1)
        name = prefix+'output'
        nodes.append(helper.make_node('MatMul', [probability, node.input[2]], list(node.output), name=name))
        protected.append(name)
    del graph.graph.node[:]
    graph.graph.node.extend(nodes)
    # Preserve the residual stream and non-compute operators in FP32, matching
    # autocast's handling of ViT residuals. Rounding every residual/layout node
    # to half amplifies error on scene changes even when synthetic checks pass.
    half_compute = {'Conv', 'ConvTranspose', 'MatMul', 'Gelu', 'Relu'}
    protected += [n.name for n in graph.graph.node if '/head/' in n.name]
    blocked = {n.op_type for n in graph.graph.node} - half_compute
    graph = convert_float_to_float16(graph, keep_io_types=True, disable_shape_infer=False,
        node_block_list=protected, op_block_list=list(set(DEFAULT_OP_BLOCK_LIST) | blocked))
    OnnxModel(graph).topological_sort(is_deterministic=True)
    with tempfile.TemporaryDirectory(prefix='.fp16-', dir=directory) as temporary:
        staging = Path(temporary)
        onnx.save_model(graph, str(staging/'depth.onnx'), save_as_external_data=True,
                        all_tensors_to_one_file=True, location='depth.weights', size_threshold=1024)
        del graph
        gc.collect()
        onnx.checker.check_model(str(staging/'depth.onnx'), full_check=True)
        for name in ('depth.onnx', 'depth.weights'):
            if (staging/name).exists(): os.replace(staging/name, directory/name)


def build_engine(onnx_path, output):
    import tensorrt as trt
    logger = trt.Logger(trt.Logger.WARNING)
    builder = trt.Builder(logger)
    network = builder.create_network(0)
    parser = trt.OnnxParser(network, logger)
    if not parser.parse_from_file(str(onnx_path)):
        raise RuntimeError('\n'.join(str(parser.get_error(i)) for i in range(parser.num_errors)))
    config = builder.create_builder_config()
    config.clear_flag(trt.BuilderFlag.TF32)
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 4 << 30)
    serialized = builder.build_serialized_network(network, config)
    if serialized is None:
        raise RuntimeError('Depth Pro 2 TensorRT engine build failed')
    output.write_bytes(bytes(serialized))


def verify(engine_path, fixture_path, metadata):
    import numpy as np
    import torch
    import tensorrt as trt
    logger = trt.Logger(trt.Logger.WARNING)
    runtime = trt.Runtime(logger)
    engine = runtime.deserialize_cuda_engine(engine_path.read_bytes())
    if engine is None: raise RuntimeError('Depth engine deserialization failed')
    context = engine.create_execution_context()
    buffers = {}
    for i in range(engine.num_io_tensors):
        name = engine.get_tensor_name(i)
        if engine.get_tensor_dtype(name) != trt.float32:
            raise RuntimeError(f'Depth engine requires FP32 public I/O: {name}')
        shape = tuple(engine.get_tensor_shape(name))
        if any(d <= 0 for d in shape): raise RuntimeError('Unbounded depth engine tensor')
        buffers[name] = torch.zeros(shape, device='cuda', dtype=torch.float32)
    stream = torch.cuda.Stream()
    stream.wait_stream(torch.cuda.current_stream())
    fixture = np.load(fixture_path)
    metrics = []
    for index, frame in enumerate(fixture['frames']):
        with torch.cuda.stream(stream):
            buffers['frame'].copy_(torch.from_numpy(frame))
        for name, value in buffers.items():
            if not context.set_tensor_address(name, value.data_ptr()): raise RuntimeError(f'Cannot bind {name}')
        if not context.execute_async_v3(stream.cuda_stream): raise RuntimeError('Depth enqueue failed')
        stream.synchronize()
        if any(not torch.isfinite(v).all().item() for v in buffers.values()):
            raise RuntimeError(f'Non-finite depth/cache tensor at stream step {index}')
        actual = buffers['inverse_depth'].cpu().numpy()
        reference = fixture[f'inverse_depth_{index}']
        error = float(np.linalg.norm(actual-reference)/max(np.linalg.norm(reference), 1e-8))
        valid = reference > 1e-4
        relative = np.abs(actual[valid]-reference[valid])/reference[valid]
        p95 = float(np.percentile(relative, 95)) if relative.size else 0.
        if error > .03 or p95 > .05:
            raise RuntimeError(f'Depth FP16 stream step {index}: relative L2={error:.6g}, p95={p95:.6g}')
        metrics.append({'step': index, 'inverse_depth_relative_l2': error, 'relative_error_p95': p95})
        for name in metadata['state_names']:
            buffers[name], buffers['next_'+name] = buffers['next_'+name], buffers[name]
    return metrics


def configured(bundle, config):
    import yaml
    target = bundle.parent.parent/'depth-configurations'/common.key({'bundle': bundle.name, 'config': config})
    target.parent.mkdir(parents=True, exist_ok=True)
    if not common.valid(target, 'manifest.yaml'):
        with tempfile.TemporaryDirectory(prefix='config-', dir=target.parent) as work:
            work = Path(work)
            for name in ('depth.engine', 'LICENSE_MODEL'):
                (work/name).symlink_to(os.path.relpath(bundle/name, work))
            metadata = yaml.safe_load((bundle/'manifest.yaml').read_text());metadata.pop('files', None)
            common.write_manifest(work, 'manifest.yaml', {**metadata, **config})
            if target.exists(): shutil.rmtree(target)
            shutil.move(str(work), str(target))
    return target


def prepare(cache, config):
    import torch
    import tensorrt as trt
    import yaml
    if not torch.cuda.is_available() or trt.__version__.split('+')[0] != common.TRT_VERSION:
        raise RuntimeError('Depth preparation needs the configured TensorRT version and an NVIDIA GPU')
    export_identity = identity(config)
    properties = torch.cuda.get_device_properties(0)
    gpu = {'name': properties.name, 'capability': list(torch.cuda.get_device_capability(0)),
           'uuid': str(properties.uuid), 'tensorrt': trt.__version__, 'torch_cuda': torch.version.cuda}
    selections = cache/'depth-selections';selections.mkdir(parents=True, exist_ok=True)
    selection = selections/(common.key({'export': export_identity, 'gpu': gpu})+'.json')
    try:
        saved = json.loads(selection.read_text());name = saved['bundle']
        bundle = (cache/'depth-engines'/name).resolve()
        if bundle.parent == (cache/'depth-engines').resolve() and common.valid(bundle, 'manifest.yaml'):
            manifest = yaml.safe_load((bundle/'manifest.yaml').read_text())
            if (manifest.get('export_identity') == export_identity or saved.get('export_identity') == export_identity) and manifest.get('gpu') == gpu:
                print('Reusing verified causal Depth Pro 2 FP16 engine; skipping download/export/build.', flush=True)
                return configured(bundle, config)
    except (OSError, KeyError, TypeError, ValueError):
        pass
    assets = cache/'depth-assets'/common.key(export_identity);assets.parent.mkdir(parents=True, exist_ok=True)
    if not common.valid(assets, 'assets.yaml'):
        with tempfile.TemporaryDirectory(prefix='export-', dir=assets.parent) as work:
            work = Path(work);config_path=work/'config.yaml';config_path.write_text(yaml.safe_dump(config))
            environment = {**os.environ, 'CUDA_VISIBLE_DEVICES': '', 'OMP_NUM_THREADS': os.environ.get('OMP_NUM_THREADS', '16')}
            subprocess.run([sys.executable, __file__, '--cache', str(cache), '--config', str(config_path),
                            '--export-assets', str(work)], env=environment, check=True)
            metadata = yaml.safe_load((work/'metadata.yaml').read_text())
            names = ['depth.onnx', 'depth_reference.npz', 'LICENSE_MODEL']
            if (work/'depth.weights').exists(): names.append('depth.weights')
            common.write_manifest(work, 'assets.yaml', {**metadata, 'export_identity': export_identity}, files=names)
            if assets.exists(): shutil.rmtree(assets)
            shutil.move(str(work), str(assets))
    else:
        print('Reusing typed FP16 Depth Pro 2 ONNX assets.', flush=True)
    metadata = yaml.safe_load((assets/'assets.yaml').read_text())
    bundle = cache/'depth-engines'/common.key({'assets': metadata['files'], 'gpu': gpu, 'workspace_bytes': 4<<30})
    bundle.parent.mkdir(parents=True, exist_ok=True)
    if not common.valid(bundle, 'manifest.yaml'):
        with tempfile.TemporaryDirectory(prefix='engine-', dir=bundle.parent) as work:
            work = Path(work)
            print(f'Building causal Depth Pro 2 FP16 engine for {properties.name}.', flush=True)
            build_engine(assets/'depth.onnx', work/'depth.engine')
            verification = verify(work/'depth.engine', assets/'depth_reference.npz', metadata)
            shutil.copyfile(assets/'LICENSE_MODEL', work/'LICENSE_MODEL')
            metadata.pop('files', None)
            common.write_manifest(work, 'manifest.yaml', {**metadata, 'gpu': gpu, 'verification': verification,
                'verification_scope': 'native causal numerical agreement, including warm-up and eviction; not scene accuracy'})
            if bundle.exists(): shutil.rmtree(bundle)
            shutil.move(str(work), str(bundle))
    with tempfile.NamedTemporaryFile(mode='w', dir=selections, delete=False) as output:
        json.dump({'bundle': bundle.name,'export_identity':export_identity}, output);temporary=Path(output.name)
    os.replace(temporary, selection)
    return configured(bundle, config)


def main():
    import yaml
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache', default='/models/cache')
    parser.add_argument('--config', default='/opt/sfm-models/depth.yaml')
    parser.add_argument('--result')
    parser.add_argument('--export-assets', help=argparse.SUPPRESS)
    args = parser.parse_args();config=configuration(args.config)
    cache=Path(args.cache).resolve();cache.mkdir(parents=True, exist_ok=True)
    if args.export_assets:
        from depth_export import export_depth, SOURCE
        destination=Path(args.export_assets)
        weights = CHECKPOINTS[config['model']]
        metadata=export_depth(checkpoint(cache, config['model']), destination, config)
        metadata.update(source_revision=SOURCE_REVISION, checkpoint_sha256=weights['sha256'],
                        checkpoint_url=CHECKPOINT_ROOT+weights['name'])
        metadata['precision_policy'] = 'FP16 dense layers; FP32 attention, residuals, normalization and inverse-depth head; TF32 disabled'
        shutil.copyfile(SOURCE/'LICENSE_MODEL', destination/'LICENSE_MODEL')
        (destination/'metadata.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
        convert(destination)
        (destination/'depth.fp32.onnx').unlink()
        return
    with (cache/'.prepare.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX);bundle=prepare(cache, config)
    if args.result: Path(args.result).write_text(str(bundle)+'\n')
    print(f'Depth Pro 2 causal FP16 bundle ready: {bundle}', flush=True)


if __name__ == '__main__':
    main()
