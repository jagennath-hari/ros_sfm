"""Export adapter for the pinned, unmodified EfficientSAM3 implementation.

This module is imported only by the CPU export worker, never by the cached
engine fast path. It does not use the upstream permissive checkpoint loader:
all trainable model parameters must be present before we export anything.
"""
import os

os.environ.setdefault('USE_PERFLIB', '0')

import numpy as np
import torch
from sam3.model_builder import build_sam3_image_model
from sam3.model.data_misc import FindStage
from sam3.model.vitdet import Attention as NativeVisionAttention
from sam3.sam.transformer import RoPEAttention

CONTEXT_LENGTH = 16


class ExportAttention(torch.autograd.Function):
    """Keep SDPA explicit instead of exporting a primitive attention graph.

    TensorRT's primitive-graph fusion diverges on this vision backbone. ONNX
    Attention (opset 23) preserves the operation and uses its supported fused
    implementation. PyTorch reference execution still uses the native SDPA.
    """
    @staticmethod
    def forward(ctx, query, key, value):
        return torch.nn.functional.scaled_dot_product_attention(query, key, value)

    @staticmethod
    def symbolic(graph, query, key, value):
        return graph.op('Attention', query, key, value).setType(query.type())


class ExportVisionAttention(torch.nn.Module):
    """Selected ViT attention expressed without complex ONNX tensors.

    Uses the original projections and cached rotary frequencies. The rotary
    multiply (a+ib)(c+id) is expanded to (ac-bd, ad+bc). This adapter supports
    the pinned LiteText vision configuration, without relative/CLS tokens.
    """
    def __init__(self, attention):
        super().__init__()
        if attention.cls_token or attention.use_rel_pos:
            raise RuntimeError('Unexpected LiteText vision attention configuration')
        self.qkv, self.proj = attention.qkv, attention.proj
        self.heads, self.use_rope = attention.num_heads, attention.use_rope
        if self.use_rope:
            self.register_buffer('rotary_cos', attention.freqs_cis.real.contiguous())
            self.register_buffer('rotary_sin', attention.freqs_cis.imag.contiguous())

    def rotate(self, value):
        pairs = value.float().reshape(*value.shape[:-1], -1, 2)
        real, imaginary = pairs[..., 0], pairs[..., 1]
        return torch.stack((real*self.rotary_cos-imaginary*self.rotary_sin,
                            real*self.rotary_sin+imaginary*self.rotary_cos), dim=-1).flatten(-2).type_as(value)

    def forward(self, value):
        batch, height, width, _ = value.shape
        qkv = self.qkv(value).reshape(batch, height*width, 3, self.heads, -1)
        query, key, content = qkv.permute(2, 0, 3, 1, 4).unbind(0)
        if self.use_rope:
            query, key = self.rotate(query), self.rotate(key)
        attended = ExportAttention.apply(query, key, content)
        attended = attended.view(batch, self.heads, height, width, -1)
        return self.proj(attended.permute(0, 2, 3, 1, 4).reshape(batch, height, width, -1))


def enable_export_operators(model):
    def replace(parent):
        for name, child in list(parent.named_children()):
            if isinstance(child, NativeVisionAttention):
                setattr(parent, name, ExportVisionAttention(child))
            else:
                replace(child)
    replace(model.backbone.vision_backbone)
    for module in model.modules():
        if isinstance(module, RoPEAttention):
            # Use the upstream real-arithmetic implementation for decoder RoPE.
            module.use_rope_real = True
            module.freqs_cis_real = module.freqs_cis.real.contiguous()
            module.freqs_cis_imag = module.freqs_cis.imag.contiguous()


def load_model(checkpoint, interactive=False):
    payload = torch.load(checkpoint, map_location='cpu', weights_only=True, mmap=True)
    state = payload.get('model', payload)
    if not isinstance(state, dict):
        raise RuntimeError('LiteText checkpoint must contain a tensor state dictionary')
    state = {('inst_interactive_predictor.model.' + name[len('tracker.'):]
              if name.startswith('tracker.') else name.removeprefix('detector.')): value
             for name, value in state.items()}
    position_key = 'backbone.language_backbone.encoder.positional_embedding.pos_embed.pos_embed'
    if position_key not in state or state[position_key].ndim != 4:
        raise RuntimeError('Checkpoint does not contain the expected LiteText positional embedding')
    checkpoint_context = state[position_key].shape[2]
    if checkpoint_context not in (16, 32, 77):
        raise RuntimeError(f'Unsupported checkpoint context length: {checkpoint_context}')
    model = build_sam3_image_model(
        checkpoint_path=None, load_from_HF=False, device='cpu', eval_mode=True,
        enable_inst_interactivity=interactive, text_encoder_type='MobileCLIP-S1',
        text_encoder_context_length=checkpoint_context)
    expected = model.state_dict()
    selected = {name: value for name, value in state.items() if name in expected}
    missing_parameters = set(dict(model.named_parameters())) - set(selected)
    if missing_parameters:
        raise RuntimeError('Incomplete LiteText checkpoint; missing parameters: ' +
                           ', '.join(sorted(missing_parameters)[:10]))
    # Shape mismatches still raise; assign avoids holding two full weight copies.
    model.load_state_dict(selected, strict=False, assign=True)
    model.backbone.language_backbone.set_context_length(CONTEXT_LENGTH)
    return model.cpu().float().eval().requires_grad_(False)


class AutomaticVisionExport(torch.nn.Module):
    def __init__(self, model):
        super().__init__()
        self.vision = model.backbone.vision_backbone
        head = model.inst_interactive_predictor.model
        self.conv0, self.conv1 = head.sam_mask_decoder.conv_s0, head.sam_mask_decoder.conv_s1
        self.register_buffer('no_mem_embed', head.no_mem_embed)

    def forward(self, pixel_values):
        _, _, features, _ = self.vision(pixel_values)
        return self.conv0(features[0]), self.conv1(features[1]), features[2] + self.no_mem_embed.reshape(1, -1, 1, 1)


class AutomaticDecoderExport(torch.nn.Module):
    def __init__(self, model):
        super().__init__()
        head = model.inst_interactive_predictor.model
        self.prompt = head.sam_prompt_encoder
        self.decoder = head.sam_mask_decoder

    def forward(self, fpn_0, fpn_1, fpn_2, point_coords, point_labels):
        sparse, dense = self.prompt(points=(point_coords, point_labels), boxes=None, masks=None)
        masks, quality, _, object_logits = self.decoder(
            image_embeddings=fpn_2, image_pe=self.prompt.get_dense_pe(),
            sparse_prompt_embeddings=sparse, dense_prompt_embeddings=dense,
            multimask_output=True, repeat_image=True, high_res_features=[fpn_0, fpn_1])
        return masks.float(), quality.float(), object_logits.sigmoid().float()


def export_automatic_sam(checkpoint, destination, batch):
    if torch.cuda.is_available():
        raise RuntimeError('Automatic export worker must hide CUDA devices')
    model = load_model(checkpoint, interactive=True)
    vision = AutomaticVisionExport(model).eval()
    decoder = AutomaticDecoderExport(model).eval()
    # A deterministic non-uniform image exercises the actual attention path.
    image = torch.rand((1, 3, 1008, 1008), generator=torch.Generator().manual_seed(73))*2-1
    points = torch.stack((torch.linspace(100, 900, batch), torch.linspace(900, 100, batch)), -1).unsqueeze(1)
    labels = torch.ones((batch, 1), dtype=torch.int64)
    with torch.inference_mode():
        native_features = vision(image)
        native_masks = decoder(*native_features, points, labels)
    enable_export_operators(model)
    with torch.inference_mode():
        features = vision(image)
        masks = decoder(*native_features, points, labels)
    for native, adapted in zip((*native_features, *native_masks), (*features, *masks)):
        torch.testing.assert_close(adapted, native, atol=1e-4, rtol=1e-4)
    names = ['fpn_0', 'fpn_1', 'fpn_2']
    torch.onnx.export(vision, (image,), str(destination/'sam3_vision.fp32.onnx'),
                      input_names=['pixel_values'], output_names=names, dynamo=False,
                      opset_version=23, external_data=True)
    torch.onnx.export(decoder, (*features, points, labels), str(destination/'sam3_decoder.fp32.onnx'),
                      input_names=[*names, 'point_coords', 'point_labels'],
                      output_names=['mask_logits', 'quality', 'object_presence'], dynamo=False,
                      opset_version=20, external_data=True)
    np.savez(destination/'sam3_vision_reference.npz', pixel_values=image.numpy(),
             **{n: v.numpy() for n, v in zip(names, native_features)})
    np.savez(destination/'sam3_decoder_reference.npz',
             **{n: v.numpy() for n, v in zip(names, native_features)},
             point_coords=points.numpy(), point_labels=labels.numpy(),
             **{n: v.numpy() for n, v in zip(['mask_logits', 'quality', 'object_presence'], native_masks)})
    return {'sam_variant': 'SAM3-LiteText-S1-16', 'sam_size': 1008,
            'fpn_shapes': [list(v.shape) for v in features],
            'mask_height': masks[0].shape[-2], 'mask_width': masks[0].shape[-1],
            'masks_per_point': masks[0].shape[1],
            'proposal_mode': 'interactive point grid; no semantic text prompts',
            'checkpoint_parameter_coverage': 'all trainable parameters checked'}
