"""Functional TensorRT export adapter for the unchanged Apple Depth Pro 2 source."""
import importlib.util
import os
from pathlib import Path

import numpy as np
import torch
from depth_pro_2.model import PRESETS, create_model_and_transforms
from depth_pro_2.network.encoder import KVCache

SOURCE = Path(os.environ.get('DEPTH_PRO_2_SOURCE', '/opt/depth-pro-2'))
_spec = importlib.util.spec_from_file_location('sfm_upstream_depth_stream', SOURCE/'demo/export/stream.py')
_upstream = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(_upstream)


class Attention(torch.autograd.Function):
    @staticmethod
    def forward(ctx, query, key, value, mask):
        return torch.nn.functional.scaled_dot_product_attention(query, key, value, attn_mask=mask)

    @staticmethod
    def symbolic(graph, query, key, value, mask):
        from torch.onnx import symbolic_helper
        inputs = [query, key, value]
        if not symbolic_helper._is_none(mask):
            inputs.append(mask)
        return graph.op('Attention', *inputs).setType(query.type())


class FunctionalStep(_upstream.CausalStep):
    """Expose upstream streaming buffers as explicit input/output tensors.

    This is a FIFO with current-frame attention and a masked, partially filled
    history. There is no future-frame buffering or fabricated repeated history.
    """
    def forward(self, frame, *states):
        self._inputs = dict(zip(self.cache_names, states))
        self._outputs = {}
        result = super().forward(frame)
        return (result.float(), *(self._outputs[n].float() for n in self.cache_names))

    def _push(self, name, latest, dim=0):
        previous = self._inputs[name]
        size = latest.shape[dim]
        updated = torch.cat([previous.narrow(dim, size, previous.shape[dim]-size), latest], dim=dim)
        self._outputs[name] = updated
        return updated

    def _attend(self, idx, query, key, value, mask=None):
        return Attention.apply(query, key, value, mask)


def export_depth(checkpoint, destination, config):
    from dataclasses import replace
    preset = replace(PRESETS[config['model']], checkpoint_uri=str(checkpoint), fov_checkpoint_uri=None)
    model, _ = create_model_and_transforms(preset, device='cpu', precision=torch.float32)
    model.requires_grad_(False)
    wrapper = FunctionalStep(model, config['window'], config['height'], config['width']).eval()
    initial = tuple(torch.zeros_like(getattr(wrapper, name)) for name in wrapper.cache_names)
    state = initial
    native_cache = KVCache(config['window'])
    from PIL import Image
    # Natural-image fixtures catch transformer precision errors that uniform
    # random pixels can hide. Include a sharp view change after history fills.
    image = Image.open(SOURCE/'assets/example.jpg').convert('RGB')
    image = image.resize((config['width'], config['height']), Image.Resampling.LANCZOS)
    base = torch.from_numpy(np.asarray(image).copy()).permute(2, 0, 1).float()[None] / 255
    frames = torch.stack([(base * (1 + .02 * (index % 3 - 1))).clamp(0, 1)
                          for index in range(config['window']+1)])
    frames[-1] = base.flip(-1)
    fixture = {'frames': frames.numpy()}
    errors = []
    with torch.inference_mode():
        for index, frame in enumerate(frames):
            native = model.predict_inverse_depth(_upstream.normalize(frame), cache=native_cache)
            result = wrapper(frame, *state)
            relative = float((result[0]-native).norm()/native.norm().clamp_min(1e-8))
            if not torch.isfinite(result[0]).all() or relative > 1e-3:
                raise RuntimeError(f'Stream export adapter differs from native frame {index}: {relative}')
            errors.append(relative)
            fixture[f'inverse_depth_{index}'] = native.numpy()
            state = result[1:]
    names = list(wrapper.cache_names)
    print(f'Native causal streaming agreement: {errors}', flush=True)
    torch.onnx.export(wrapper, (frames[0], *initial), str(destination/'depth.fp32.onnx'),
                      input_names=['frame', *names], output_names=['inverse_depth', *('next_'+n for n in names)],
                      opset_version=23, dynamo=False, external_data=True)
    np.savez(destination/'depth_reference.npz', **fixture)
    return {'schema_version': 1, 'precision': 'fp16', 'model': config['model'],
            'width': config['width'], 'height': config['height'], 'window': config['window'],
            'stream_mode': 'unbuffered', 'state_names': names,
            'verification_inputs': 'upstream example image, exposure changes and mirrored view after history fills',
            'state_shapes': {n:list(v.shape) for n,v in zip(names,initial)},
            'native_adapter_relative_l2': errors, 'focal_source': 'calibrated CameraInfo.P[0]',
            'depth_formula': 'depth_m = fx_px / (image_width * focal_normalized_inverse_depth)',
            'license': 'Apple LICENSE_MODEL: research purposes only'}
