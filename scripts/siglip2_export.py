"""Official Google SigLIP 2 checkpoint adapters, used only during preparation."""
from pathlib import Path

REPO = 'google/siglip2-base-patch16-256'
REVISION = '3f9f96cb90da5dbc758b01813f2f6f1aee24c1ab'
CHECKSUM = '6125cacc01fa93bdc98a0c5101cefcd69b2ed1f8ab4f38d86f4ad5984f5dc863'
MODEL_ID = REPO + '@' + REVISION
DIMENSION, IMAGE_SIZE, CONTEXT = 768, 256, 64


def export_siglip(destination, batch):
    import hashlib
    import numpy as np
    import torch
    from huggingface_hub import snapshot_download
    from transformers import AutoTokenizer, SiglipModel
    root = Path(snapshot_download(REPO, revision=REVISION, token=False,
                allow_patterns=['*.json', '*.model', 'model.safetensors']))
    with (root/'model.safetensors').open('rb') as source:
        checksum = hashlib.file_digest(source, 'sha256').hexdigest()
    if checksum != CHECKSUM:
        raise RuntimeError('SigLIP 2 checkpoint checksum mismatch')
    model = SiglipModel.from_pretrained(root, local_files_only=True,
                                       attn_implementation='eager').cpu().float().eval().requires_grad_(False)
    if model.config.vision_config.image_size != IMAGE_SIZE or model.config.text_config.hidden_size != DIMENSION:
        raise RuntimeError('Unexpected SigLIP 2 architecture')
    tokenizer = AutoTokenizer.from_pretrained(root, local_files_only=True)
    tokenizer.save_pretrained(destination/'tokenizer')

    class Vision(torch.nn.Module):
        def __init__(self):
            super().__init__(); self.model = model.vision_model

        def forward(self, crops):
            return self.model(pixel_values=crops).pooler_output.float()

    class Text(torch.nn.Module):
        def __init__(self):
            super().__init__(); self.model = model.text_model

        def forward(self, input_ids):
            # SigLIP uses bidirectional attention and last-position pooling.
            # Its training contract includes all max-length padding tokens.
            return torch.nn.functional.normalize(self.model(input_ids=input_ids).pooler_output.float(),dim=-1)

    generator = torch.Generator().manual_seed(42)
    crops = torch.rand(batch, 3, IMAGE_SIZE, IMAGE_SIZE, generator=generator)*2-1
    texts = ['a red fire extinguisher', 'a wooden door', 'green trees beside a building']
    tokens = tokenizer(texts, padding='max_length', max_length=CONTEXT, truncation=True,
                       return_attention_mask=False, return_tensors='pt')['input_ids']
    metrics = {}
    for name, wrapper, input_name, value in [('siglip_image', Vision().eval(), 'crops', crops),
                                            ('siglip_text', Text().eval(), 'input_ids', tokens[:1])]:
        with torch.inference_mode():
            reference = wrapper(value)
        torch.onnx.export(wrapper, (value,), str(destination/f'{name}.fp32.onnx'),
                          input_names=[input_name], output_names=['embeddings'],
                          dynamo=False, opset_version=20, external_data=True)
        np.savez(destination/f'{name}_reference.npz', **{input_name:value.numpy()}, embeddings=reference.numpy())
        metrics[name+'_shape'] = list(reference.shape)
    return {'encoder_family':'siglip2', 'encoder_repo':REPO, 'encoder_revision':REVISION,
            'encoder_checkpoint_sha256':CHECKSUM, 'embedding_model':MODEL_ID,
            'embedding_dim':DIMENSION, 'encoder_size':IMAGE_SIZE, 'text_context':CONTEXT,
            'text_policy':'right padding to 64; bidirectional attention without padding mask; last-position pooling',
            'image_mean':[.5,.5,.5], 'image_std':[.5,.5,.5], **metrics}
