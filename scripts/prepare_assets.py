#!/usr/bin/env python3
"""Prepare independently cached semantic and depth engines before system startup."""
import argparse
import subprocess

parser=argparse.ArgumentParser(description=__doc__)
parser.add_argument('--cache',default='/models/cache')
parser.add_argument('--semantic-config',default='/opt/sfm-models/automatic.yaml')
parser.add_argument('--depth-config',default='/opt/sfm-models/depth.yaml')
parser.add_argument('--skip-depth',action='store_true')
parser.add_argument('--skip-semantics',action='store_true')
args=parser.parse_args()
if not args.skip_semantics:
    subprocess.run(['sfm-prepare-models','--cache',args.cache,'--config',args.semantic_config],check=True)
if not args.skip_depth:
    subprocess.run(['sfm-prepare-depth','--cache',args.cache,'--config',args.depth_config],check=True)
