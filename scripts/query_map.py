#!/usr/bin/env python3
"""Encode live map text queries with the cached FP16 SigLIP 2 TensorRT engine."""
import argparse
import hashlib
import os
from pathlib import Path


def main():
    import rclpy
    from rclpy.node import Node
    from rcl_interfaces.srv import GetParameters,SetParametersAtomically
    from rclpy.parameter import Parameter
    import yaml
    from siglip2_export import MODEL_ID,DIMENSION,CONTEXT
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--text',required=True,help='Natural-language query; empty string clears it')
    parser.add_argument('--node',default='/sfm/structure_from_motion')
    parser.add_argument('--cache',default='/models/cache')
    parser.add_argument('--bundle',help='Prepared SigLIP 2 bundle; normally selected from the cache')
    args=parser.parse_args()
    os.environ.setdefault('HF_HOME',str(Path(args.cache)/'huggingface'))
    rclpy.init();node=Node('sfm_query_client')
    def response(client,request):
        if not client.wait_for_service(timeout_sec=10):raise RuntimeError('Mapper parameter service unavailable')
        future=client.call_async(request);rclpy.spin_until_future_complete(node,future,timeout_sec=30)
        if not future.done() or future.exception():raise RuntimeError('Query request failed/timed out')
        return future.result()
    try:
        embedding=[]
        if args.text.strip():
            get=node.create_client(GetParameters,args.node.rstrip('/')+'/get_parameters')
            request=GetParameters.Request();request.names=['embedding_model','embedding_dim','semantic_bundle']
            values=response(get,request).values
            if values[0].string_value!=MODEL_ID or values[1].integer_value!=DIMENSION:
                raise RuntimeError('Live mapper uses a different embedding model; text/image feature spaces must match')
            # A path from another container is only a hint; local configurations
            # may mount the same cache under a different prefix.
            candidates=[Path(args.bundle)] if args.bundle else [Path(values[2].string_value),*sorted((Path(args.cache)/'configurations').glob('*'))]
            bundle=None
            for candidate in candidates:
                try:
                    manifest=yaml.safe_load((candidate/'manifest.yaml').read_text())
                    if manifest.get('embedding_model')!=MODEL_ID or manifest.get('schema_version')!=4:continue
                    files=manifest['files'];needed=['siglip_text.engine']+[name for name in files if name.startswith('tokenizer/')]
                    if len(needed)<3:continue
                    for name in needed:
                        with (candidate/name).open('rb') as source:
                            if hashlib.file_digest(source,'sha256').hexdigest()!=files[name]:raise ValueError('Corrupt text assets')
                    bundle=candidate;break
                except (OSError,KeyError,TypeError,ValueError,yaml.YAMLError):continue
            if bundle is None:raise RuntimeError('No verified SigLIP 2 engine/tokenizer bundle; run prepare-models first')
            from transformers import AutoTokenizer
            import tensorrt as trt
            import torch
            tokenizer=AutoTokenizer.from_pretrained(bundle/'tokenizer',local_files_only=True)
            tokens=tokenizer([args.text],padding='max_length',max_length=CONTEXT,truncation=True,
                             return_attention_mask=False,return_tensors='pt')['input_ids'].to('cuda').contiguous()
            logger=trt.Logger(trt.Logger.WARNING);runtime=trt.Runtime(logger)
            engine=runtime.deserialize_cuda_engine((bundle/'siglip_text.engine').read_bytes())
            if engine is None:raise RuntimeError('Cannot deserialize SigLIP 2 text engine on this GPU')
            context=engine.create_execution_context();output=torch.empty((1,DIMENSION),device='cuda',dtype=torch.float32)
            for name,tensor in [('input_ids',tokens),('embeddings',output)]:
                if tuple(engine.get_tensor_shape(name))!=tuple(tensor.shape) or not context.set_tensor_address(name,tensor.data_ptr()):
                    raise RuntimeError('SigLIP 2 text engine binding/shape mismatch')
            stream=torch.cuda.Stream()
            stream.wait_stream(torch.cuda.current_stream())
            if not context.execute_async_v3(stream.cuda_stream):raise RuntimeError('SigLIP 2 TensorRT text inference failed')
            stream.synchronize();embedding=output[0].cpu().tolist()
        client=node.create_client(SetParametersAtomically,args.node.rstrip('/')+'/set_parameters_atomically')
        request=SetParametersAtomically.Request()
        request.parameters=[Parameter('query_embedding',Parameter.Type.DOUBLE_ARRAY,embedding).to_parameter_msg(),
                            Parameter('query_text',value=args.text).to_parameter_msg()]
        result=response(client,request).result
        if not result.successful:raise RuntimeError(result.reason)
        print('Map query updated; select Intensity / query_score in RViz.')
    finally:node.destroy_node();rclpy.shutdown()


if __name__=='__main__':main()
