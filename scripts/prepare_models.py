#!/usr/bin/env python3
"""Download pinned models, convert to FP16, and build GPU-specific TensorRT engines.

Runs at container startup, never during colcon/Docker build. No INT8 calibration
or quantization is performed. Network internals use FP16 with selected sensitive
operators in FP32; external image/features I/O remains FP32 for CUDA kernels.
"""
import argparse
import fcntl
import hashlib
import importlib.metadata
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

SAM_REPO = 'Simon7108528/EfficientSAM3'
SAM_CHECKPOINT = 'sam3_litetext/efficient_sam3_image_encoder_mobileclip_s1_ctx16.pt'
SAM_CHECKSUM = 'ce5fb039e09fce067e11825a68a27fcdab114c9fd74e0d9e1782724c0073a43d'
SAM_SOURCE_REVISION = 'bd0936c788fed8d51fa799437f05abd97b401b06'
SAM_REVISION = '85b05896928f974e308f889d7ccb2eefc069de98'
from siglip2_export import REPO as ENCODER_REPO, REVISION as ENCODER_REVISION, MODEL_ID
MODEL_NAMES = ('sam3_vision', 'sam3_decoder', 'siglip_image', 'siglip_text')
TRT_VERSION = '11.4.0.106'


def digest(path):
    h = hashlib.sha256()
    with Path(path).open('rb') as f:
        for chunk in iter(lambda: f.read(8 * 1024 * 1024), b''):
            h.update(chunk)
    return h.hexdigest()


def key(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True).encode()).hexdigest()[:24]


def export_identity(config):
    return {'schema_version': 4, 'architecture': {'batch_size': config['batch_size']}, 'sam_repo': SAM_REPO,
            'sam_revision': SAM_REVISION, 'sam_checkpoint_sha256': SAM_CHECKSUM,
            'sam_source_revision': SAM_SOURCE_REVISION,
            'encoder_repo': ENCODER_REPO, 'encoder_revision': ENCODER_REVISION, 'precision': 'fp16',
            'preparer_sha256': digest(__file__),
            'adapter_sha256': digest(Path(__file__).with_name('litetext_export.py')),
            'encoder_adapter_sha256': digest(Path(__file__).with_name('siglip2_export.py')),
            'packages': {p: importlib.metadata.version(p) for p in
                         ('torch', 'transformers', 'timm', 'onnx', 'onnxruntime')}}


def deployment_assets(directory):
    required = []
    for model in MODEL_NAMES:
        required += [f'{model}.onnx', f'{model}_reference.npz']
        if (directory / f'{model}.weights').exists():
            required.append(f'{model}.weights')
    required += [str(p.relative_to(directory)) for p in (directory/'tokenizer').rglob('*') if p.is_file()]
    return required


def valid(directory, manifest_name):
    """Verify cached files before reuse; an interrupted build never becomes valid."""
    import yaml
    try:
        manifest = yaml.safe_load((directory / manifest_name).read_text())
        return bool(manifest['files']) and all(
            (directory / name).is_file() and digest(directory / name) == checksum
            for name, checksum in manifest['files'].items())
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
        return False


def write_manifest(directory, name, metadata, files=None):
    import yaml
    paths = [directory / filename for filename in files] if files is not None else [
        p for p in directory.rglob('*') if p.is_file() and p.name != name]
    metadata['files'] = {str(p.relative_to(directory)): digest(p) for p in paths}
    (directory / name).write_text(yaml.safe_dump(metadata, sort_keys=False))


def reusable_sam(cache, destination, config):
    """Reuse verified SAM exports from the old CLIP bundle when its adapter matches."""
    import yaml
    for path in sorted((cache/'assets').glob('*/assets.yaml')):
        try:
            saved = yaml.safe_load(path.read_text()); identity = saved['export_identity']
            if (saved['sam_checkpoint_sha256'] != SAM_CHECKSUM or saved['sam_source_revision'] != SAM_SOURCE_REVISION or
                saved['batch_size'] != config['batch_size'] or saved['precision'] != 'fp16' or
                identity['adapter_sha256'] != digest(Path(__file__).with_name('litetext_export.py')) or
                any(identity['packages'][name] != importlib.metadata.version(name) for name in ('torch','timm','onnx','onnxruntime'))):
                continue
            names = [name for name in saved['files'] if name.startswith('sam3_')]
            needed = {f'{name}{suffix}' for name in ('sam3_vision','sam3_decoder') for suffix in ('.onnx','_reference.npz')}
            if not needed.issubset(names) or any(digest(path.parent/name)!=saved['files'][name] for name in names):
                continue
            for name in names: os.link(path.parent/name,destination/name)
            print('Reusing verified SAM3 FP16 ONNX assets; only the region encoder changes.',flush=True)
            return {name:saved[name] for name in ('sam_variant','sam_size','fpn_shapes','mask_height','mask_width',
                    'masks_per_point','proposal_mode','checkpoint_parameter_coverage')}
        except (OSError,KeyError,TypeError,ValueError,yaml.YAMLError):
            continue
    return None


def export_models(destination, config, cache):
    from huggingface_hub import hf_hub_download
    from siglip2_export import export_siglip
    metadata = {'schema_version':4, 'precision':'fp16', 'batch_size':config['batch_size'],
                'sam_repo':SAM_REPO, 'sam_revision':SAM_REVISION,
                'sam_checkpoint':SAM_CHECKPOINT, 'sam_checkpoint_sha256':SAM_CHECKSUM,
                'sam_source_revision':SAM_SOURCE_REVISION,
                'region_policy':'automatic point proposals, quality/stability filtering and mask IoU NMS',
                'crop_policy':'masked bounding box, square black padding, CUDA bilinear resize to 256; RGB normalized with mean/std 0.5'}
    sam = reusable_sam(cache,destination,config)
    if sam is None:
        from litetext_export import export_automatic_sam
        print('Checking/downloading pinned public SAM3-LiteText weights.',flush=True)
        checkpoint=hf_hub_download(SAM_REPO,SAM_CHECKPOINT,revision=SAM_REVISION,token=False)
        if digest(checkpoint)!=SAM_CHECKSUM:raise RuntimeError('Public LiteText checkpoint checksum mismatch')
        sam=export_automatic_sam(checkpoint,destination,config['batch_size'])
    metadata.update(sam)
    print('Preparing pinned Google SigLIP 2 image and text encoders.',flush=True)
    metadata.update(export_siglip(destination,config['batch_size']))
    convert_models_to_fp16(destination)
    return metadata


def convert_models_to_fp16(destination):
    import gc
    import onnx
    from onnxruntime.transformers.float16 import convert_float_to_float16, DEFAULT_OP_BLOCK_LIST
    from onnxruntime.transformers.onnx_model import OnnxModel
    # TensorRT 11 uses strong typing. Type inference is essential: the converter
    # needs intermediate value_info to insert FP32 boundary casts for blocked
    # operators such as LayerNormalization, including their scale/bias inputs.
    for name in MODEL_NAMES:
        source = destination / f'{name}.fp32.onnx'
        if not source.exists():continue  # Already verified/reused FP16 SAM assets.
        print(f'Converting {name} network weights/operators to FP16.', flush=True)
        graph = onnx.load(str(source), load_external_data=True)
        protected = [node.name for node in graph.graph.node if 'context_module' in node.name]
        graph = convert_float_to_float16(graph, keep_io_types=True, disable_shape_infer=False,
                                        node_block_list=protected,
                                        op_block_list=list(set(DEFAULT_OP_BLOCK_LIST) | {
                                            'LayerNormalization', 'Softmax', 'ReduceMean',
                                            'ReduceSum', 'Pow', 'Sqrt', 'Exp'}))
        # Conversion appends boundary Cast nodes; order producers before their
        # consumers before serializing and running full ONNX validation.
        OnnxModel(graph).topological_sort(is_deterministic=True)
        # A fresh directory also prevents ONNX from appending to old external
        # weight files when conversion is retried.
        with tempfile.TemporaryDirectory(prefix=f'.{name}-fp16-', dir=destination) as temporary:
            staging = Path(temporary)
            target = staging / f'{name}.onnx'
            onnx.save_model(graph, str(target), save_as_external_data=True,
                            all_tensors_to_one_file=True, location=f'{name}.weights', size_threshold=1024)
            del graph
            gc.collect()
            # Structural checking alone accepts mixed-type normalization. Full
            # checking includes type inference and rejects it before caching.
            onnx.checker.check_model(str(target), full_check=True)
            weights = staging / f'{name}.weights'
            if weights.exists():
                os.replace(weights, destination / weights.name)
            os.replace(target, destination / target.name)


def build_engine(onnx_path, output):
    import tensorrt as trt
    logger = trt.Logger(trt.Logger.WARNING)
    builder = trt.Builder(logger)
    network = builder.create_network(0)  # TRT 11 networks are strongly typed.
    parser = trt.OnnxParser(network, logger)
    if not parser.parse_from_file(str(onnx_path)):
        errors = '\n'.join(str(parser.get_error(i)) for i in range(parser.num_errors))
        raise RuntimeError(f'Cannot parse {onnx_path.name}:\n{errors}')
    config = builder.create_builder_config()
    config.set_memory_pool_limit(trt.MemoryPoolType.WORKSPACE, 4 << 30)
    serialized = builder.build_serialized_network(network, config)
    if serialized is None:
        raise RuntimeError(f'TensorRT engine build failed: {onnx_path.name}')
    output.write_bytes(bytes(serialized))


def verify_engine(engine_path, fixture_path):
    """Check actual TensorRT outputs against pre-conversion PyTorch outputs."""
    import numpy as np
    import tensorrt as trt
    import torch
    logger = trt.Logger(trt.Logger.WARNING)
    runtime = trt.Runtime(logger)
    engine = runtime.deserialize_cuda_engine(engine_path.read_bytes())
    if engine is None:
        raise RuntimeError(f'Cannot deserialize {engine_path.name}')
    context = engine.create_execution_context()
    fixture = np.load(fixture_path)
    buffers = {}
    for i in range(engine.num_io_tensors):
        name = engine.get_tensor_name(i)
        dtype = engine.get_tensor_dtype(name)
        torch_dtype = {trt.float32: torch.float32, trt.int64: torch.int64}.get(dtype)
        if torch_dtype is None:
            raise RuntimeError(f'Unexpected engine I/O dtype for {name}: {dtype}')
        shape = tuple(engine.get_tensor_shape(name))
        if engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
            buffers[name] = torch.from_numpy(fixture[name].copy()).to('cuda').contiguous()
        else:
            buffers[name] = torch.empty(shape, dtype=torch_dtype, device='cuda')
        if tuple(buffers[name].shape) != shape or buffers[name].dtype != torch_dtype:
            raise RuntimeError(f'Engine I/O contract mismatch: {name}')
        if not context.set_tensor_address(name, buffers[name].data_ptr()):
            raise RuntimeError(f'Engine address binding failed: {name}')
    stream = torch.cuda.Stream()
    stream.wait_stream(torch.cuda.current_stream())
    if not context.execute_async_v3(stream.cuda_stream):
        raise RuntimeError(f'Engine verification enqueue failed: {engine_path.name}')
    stream.synchronize()
    metrics = {}
    for name, buffer in buffers.items():
        if engine.get_tensor_mode(name) == trt.TensorIOMode.INPUT:
            continue
        actual = buffer.cpu().numpy()
        reference = fixture[name]
        if not np.isfinite(actual).all():
            raise RuntimeError(f'Non-finite FP16 output: {name}')
        if name == 'embeddings':
            cosine = (actual * reference).sum(-1) / np.maximum(
                np.linalg.norm(actual, axis=-1) * np.linalg.norm(reference, axis=-1), 1e-12)
            metrics['minimum_embedding_cosine'] = float(cosine.min())
            if cosine.min() < .99:
                raise RuntimeError(f'Encoder FP16/reference embedding cosine {cosine.min():.6g} is below 0.99')
        elif name in ('semantic_logits', 'mask_logits'):
            probability = lambda x: 1 / (1 + np.exp(-np.clip(x, -80, 80)))
            error = np.abs(probability(actual) - probability(reference))
            metrics['mask_probability_mae'] = float(error.mean())
            metrics['mask_probability_max_error'] = float(error.max())
            if error.mean() > .02 or error.max() > .2:
                raise RuntimeError(f'SAM FP16/reference mask probability error exceeds tolerance: '
                                   f'mean={error.mean():.6g}, max={error.max():.6g}')
        elif name in ('presence', 'object_presence', 'quality'):
            metrics[name + '_absolute_error'] = float(np.abs(actual-reference).max())
            if metrics[name + '_absolute_error'] > .05:
                raise RuntimeError(f'SAM FP16/reference presence error exceeds tolerance: '
                                   f'{metrics[name + '_absolute_error']:.6g}')
        elif name.startswith('fpn_'):
            error = np.linalg.norm(actual-reference) / max(float(np.linalg.norm(reference)), 1e-12)
            metrics[f'{name}_relative_l2_error'] = float(error)
            if error > .05:
                raise RuntimeError(f'SAM vision FP16/reference relative L2 error exceeds 0.05: '
                                   f'{name}={error:.6g}')
    return metrics


def prepare(cache, config):
    import torch
    import tensorrt as trt
    import yaml
    if not torch.cuda.is_available():
        raise RuntimeError('FP16 engine preparation requires an NVIDIA GPU; check Docker GPU passthrough')
    if trt.__version__.split('+')[0] != TRT_VERSION:
        raise RuntimeError(f'Expected TensorRT {TRT_VERSION}; found {trt.__version__}')
    identity = export_identity(config)
    properties = torch.cuda.get_device_properties(0)
    gpu = {'name': properties.name, 'capability': list(torch.cuda.get_device_capability(0)),
           'uuid': str(properties.uuid), 'tensorrt': trt.__version__, 'torch_cuda': torch.version.cuda}
    selections = cache / 'selections'
    selections.mkdir(parents=True, exist_ok=True)
    selection = selections / (key({'export': identity, 'gpu': gpu}) + '.json')
    # Check the completed engine bundle before inspecting source/ONNX assets.
    # An engine-only cache can therefore start without redownloading checkpoints.
    try:
        saved = json.loads(selection.read_text())
        bundle = (cache / 'engines' / saved['bundle']).resolve()
        if bundle.parent == (cache / 'engines').resolve() and valid(bundle, 'manifest.yaml'):
            manifest = yaml.safe_load((bundle / 'manifest.yaml').read_text())
            if (manifest.get('schema_version') == 4 and manifest.get('gpu') == gpu and
                    (manifest.get('export_identity') == identity or saved.get('export_identity') == identity) and manifest.get('precision') == 'fp16'):
                print('Reusing cached FP16 TensorRT engines; skipping download, export and conversion.', flush=True)
                return configured_bundle(bundle, config)
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError):
        pass
    assets = cache / 'assets' / key(identity)
    assets.parent.mkdir(parents=True, exist_ok=True)
    if not valid(assets, 'assets.yaml'):
        with tempfile.TemporaryDirectory(prefix='export-', dir=assets.parent) as staging:
            directory = Path(staging)
            config_path = directory / '_export_config.yaml'
            config_path.write_text(yaml.safe_dump(config))
            # Upstream device discovery creates positional caches on the best
            # visible device. Hide GPUs in a separate CPU export process so
            # these caches cannot disagree with the CPU model parameters.
            environment = {**os.environ, 'CUDA_VISIBLE_DEVICES': '', 'USE_PERFLIB': '0'}
            subprocess.run([sys.executable, str(Path(__file__).resolve()), '--cache', str(cache),
                            '--config', str(config_path), '--export-assets', str(directory)],
                           env=environment, check=True)
            metadata_path = directory / '_export_metadata.yaml'
            metadata = yaml.safe_load(metadata_path.read_text())
            config_path.unlink(); metadata_path.unlink()
            write_manifest(directory, 'assets.yaml', {**metadata, 'export_identity': identity},
                           files=deployment_assets(directory))
            if assets.exists():
                shutil.rmtree(assets)
            shutil.move(str(directory), str(assets))
    else:
        print('Reusing saved FP16 ONNX assets; skipping model download/export/conversion.', flush=True)
    metadata = yaml.safe_load((assets / 'assets.yaml').read_text())
    engine_identity = {'assets': metadata['files'], 'gpu': gpu, 'workspace_bytes': 4 << 30}
    bundle = cache / 'engines' / key(engine_identity)
    bundle.parent.mkdir(parents=True, exist_ok=True)
    if not valid(bundle, 'manifest.yaml'):
        with tempfile.TemporaryDirectory(prefix='engine-', dir=bundle.parent) as staging:
            directory = Path(staging)
            verification = {}
            for name in MODEL_NAMES:
                model_key = key({'gpu': gpu, 'workspace_bytes': 4 << 30,
                                 'files': {k: v for k, v in metadata['files'].items() if k.startswith(name)}})
                compiled = cache / 'compiled' / model_key
                compiled.parent.mkdir(parents=True, exist_ok=True)
                if not valid(compiled, 'verification.yaml'):
                    with tempfile.TemporaryDirectory(prefix='compile-', dir=compiled.parent) as work:
                        work = Path(work)
                        print(f'Building {name} FP16 TensorRT engine for {properties.name}.', flush=True)
                        build_engine(assets / f'{name}.onnx', work / 'model.engine')
                        metrics = verify_engine(work / 'model.engine', assets / f'{name}_reference.npz')
                        write_manifest(work, 'verification.yaml', {'metrics': metrics})
                        if compiled.exists(): shutil.rmtree(compiled)
                        shutil.move(str(work), str(compiled))
                else:
                    print(f'Reusing compatible {name} FP16 engine.', flush=True)
                verification[name] = yaml.safe_load((compiled/'verification.yaml').read_text())['metrics']
                os.link(compiled/'model.engine', directory/f'{name}.engine')
            shutil.copytree(assets/'tokenizer',directory/'tokenizer')
            metadata.pop('files', None)
            write_manifest(directory, 'manifest.yaml', {**metadata, 'gpu': gpu,
                           'verification': verification,
                           'verification_scope': 'synthetic numerical export checks; dataset visual validation still required'})
            if bundle.exists():
                shutil.rmtree(bundle)
            shutil.move(str(directory), str(bundle))
    # Publish the selection only after engines, checksums and numerical checks
    # have completed. Failed or interrupted preparation never becomes reusable.
    with tempfile.NamedTemporaryFile(mode='w', prefix='.selection-', dir=selections, delete=False) as temporary:
        temporary.write(json.dumps({'bundle': bundle.name, 'export_identity': identity}) + '\n')
        selection_temp = Path(temporary.name)
    try:
        os.replace(selection_temp, selection)
    finally:
        selection_temp.unlink(missing_ok=True)
    return configured_bundle(bundle, config)


def configured_bundle(bundle, config):
    """Runtime thresholds do not invalidate exported graphs or compiled engines."""
    import yaml
    target = bundle.parent.parent / 'configurations' / key({'bundle': bundle.name, 'config': config})
    target.parent.mkdir(parents=True, exist_ok=True)
    if not valid(target, 'manifest.yaml'):
        with tempfile.TemporaryDirectory(prefix='config-', dir=target.parent) as temporary:
            staging = Path(temporary)
            for name in [model+'.engine' for model in MODEL_NAMES]:
                (staging/name).symlink_to(os.path.relpath(bundle/name, staging))
            (staging/'tokenizer').mkdir()
            for source in (bundle/'tokenizer').iterdir():
                (staging/'tokenizer'/source.name).symlink_to(os.path.relpath(source,staging/'tokenizer'))
            metadata = yaml.safe_load((bundle/'manifest.yaml').read_text())
            metadata.pop('files', None)
            write_manifest(staging, 'manifest.yaml', {**metadata, **config})
            if target.exists(): shutil.rmtree(target)
            shutil.move(str(staging), str(target))
    return target


def main():
    import yaml
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cache', default='/models/cache')
    parser.add_argument('--config', default='/opt/sfm-models/automatic.yaml')
    parser.add_argument('--result', help='Write the completed engine bundle path here')
    parser.add_argument('--export-assets', help=argparse.SUPPRESS)
    args = parser.parse_args()
    config = yaml.safe_load(Path(args.config).read_text())
    defaults = {'batch_size': 8, 'points_per_side': 8, 'max_regions': 32,
                'quality_threshold': .8, 'stability_threshold': .9, 'nms_threshold': .75,
                'min_mask_area': 64, 'max_mask_fraction': .98}
    if not isinstance(config, dict) or set(config) - set(defaults):
        parser.error('Expected automatic proposal settings; semantic class lists are not used')
    config = {**defaults, **config}
    for name, limit in [('batch_size', 16), ('points_per_side', 16), ('max_regions', 128), ('min_mask_area', 100000)]:
        if type(config[name]) is not int or not 1 <= config[name] <= limit:
            parser.error(f'{name} must be an integer in 1..{limit}')
    if config['points_per_side']**2 % config['batch_size']:
        parser.error('points_per_side squared must be divisible by batch_size')
    if config['max_regions'] % config['batch_size']:
        parser.error('max_regions must be divisible by batch_size')
    for name in ('quality_threshold', 'stability_threshold', 'nms_threshold', 'max_mask_fraction'):
        if isinstance(config[name], bool) or not isinstance(config[name], (float, int)) or not 0 < config[name] < 1:
            parser.error(f'{name} must be between zero and one')
    cache = Path(args.cache).resolve()
    cache.mkdir(parents=True, exist_ok=True)
    os.environ.setdefault('HF_HOME', str(cache / 'huggingface'))
    if args.export_assets:
        destination = Path(args.export_assets)
        metadata = export_models(destination, config, cache)
        (destination / '_export_metadata.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False))
        return
    # Protect concurrent launches sharing the cache.
    with (cache / '.prepare.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        bundle = prepare(cache, config)
    if args.result:
        Path(args.result).write_text(str(bundle) + '\n')
    print(f'FP16 engine bundle ready: {bundle}', flush=True)


if __name__ == '__main__':
    main()
