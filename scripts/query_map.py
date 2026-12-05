#!/usr/bin/env python3
"""Set a live map's optional CLIP query using the existing public checkpoint cache."""
import argparse
import os
from pathlib import Path


def main():
    import rclpy
    from rclpy.node import Node
    from rcl_interfaces.srv import SetParametersAtomically
    from rclpy.parameter import Parameter
    import open_clip
    import torch
    from huggingface_hub import hf_hub_download
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--text', required=True, help='Natural-language query; empty string clears it')
    parser.add_argument('--node', default='/sfm/structure_from_motion')
    parser.add_argument('--cache', default='/models/cache')
    args=parser.parse_args()
    os.environ.setdefault('HF_HOME',str(Path(args.cache)/'huggingface'))
    embedding=[]
    if args.text.strip():
        path=hf_hub_download('laion/CLIP-ViT-B-16-laion2B-s34B-b88K','open_clip_model.safetensors',
            revision='7288da5a0d6f0b51c4a2b27c624837a9236d0112',token=False,local_files_only=True,cache_dir=str(Path(args.cache)/'huggingface'/'hub'))
        model,_,_=open_clip.create_model_and_transforms('ViT-B-16',pretrained=path,device='cpu',precision='fp32',force_quick_gelu=False)
        model.eval()
        with torch.inference_mode():
            embedding=model.encode_text(open_clip.get_tokenizer('ViT-B-16')([args.text]),normalize=True)[0].tolist()
    rclpy.init();node=Node('sfm_query_client')
    try:
        client=node.create_client(SetParametersAtomically,args.node.rstrip('/')+'/set_parameters_atomically')
        if not client.wait_for_service(timeout_sec=10):raise RuntimeError('Mapper parameter service unavailable')
        request=SetParametersAtomically.Request()
        request.parameters=[Parameter('query_embedding',Parameter.Type.DOUBLE_ARRAY,embedding).to_parameter_msg(),
                            Parameter('query_text',value=args.text).to_parameter_msg()]
        future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=15)
        if not future.done() or future.exception():raise RuntimeError('Query request failed/timed out')
        if not future.result().result.successful:raise RuntimeError(future.result().result.reason)
        print('Map query updated; select Intensity / query_score in RViz.')
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
