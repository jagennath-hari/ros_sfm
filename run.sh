#!/usr/bin/env bash
set -euo pipefail
repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
usage() {
  cat <<'HELP'
Usage: ./run.sh [run|build|smoke|shell] [options] [-- command ...]

Build the cached CUDA -> Jazzy -> application stages and start the mapper.
  --cpu             Run on CPU; keep the same CUDA-capable image
  --no-build        Reuse the local image (default: build before running)
  --bag PATH        Replay a prepared ROS 2 bag after the mapper is ready
  --model PATH      Mount TorchScript segmentation weights read-only
  --profile PATH    Dataset topic/TF/component profile YAML (read-only)
  --params PATH     Optional mapper ROS 2 parameter YAML (read-only)
  --output PATH     Fresh run directory (default: output/run-<timestamp>-<pid>)
  --rate NUMBER     Bag playback rate (default: 0.5)
  --dry-run         Print commands without Docker calls or directory creation
  -h, --help        Show help

Examples:
  ./run.sh build
  ./run.sh smoke --cpu
  ./run.sh --bag ./data/prepared_bag --model ./models/segmentation.pt
  ./run.sh --cpu --params ./my_params.yaml
  ./run.sh shell --cpu --no-build
  ./run.sh --cpu --no-build -- ros2 launch sfm semantic_sfm.launch.py --show-args

Requires Docker with Buildx/Bake. GPU execution requires a working NVIDIA
host driver and NVIDIA Container Toolkit. No host ROS installation is needed.
The bag must already contain the mapper's registered RGB-D inputs and poses.
HELP
}
fail() { printf 'run.sh: %s\n' "$*" >&2; exit 2; }
need_value() { [[ $# -ge 2 && -n "$2" ]] || fail "$1 requires a value"; }
action=run
device=cuda
build=true
dry_run=false
bag_path= model_path= params_path= profile_path= output_path=
rate=0.5
image="${SFM_IMAGE:-ros-sfm:jazzy-cuda}"
custom=()
if [[ $# -gt 0 ]]; then
  case "$1" in run|build|smoke|shell) action="$1"; shift ;; esac
fi
while [[ $# -gt 0 ]]; do
  case "$1" in
    --cpu) device=cpu; shift ;;
    --no-build) build=false; shift ;;
    --dry-run) dry_run=true; shift ;;
    --bag) need_value "$@"; bag_path="$2"; shift 2 ;;
    --model) need_value "$@"; model_path="$2"; shift 2 ;;
    --profile) need_value "$@"; profile_path="$2"; shift 2 ;;
    --params) need_value "$@"; params_path="$2"; shift 2 ;;
    --output) need_value "$@"; output_path="$2"; shift 2 ;;
    --rate) need_value "$@"; rate="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    --) shift; custom=("$@"); break ;;
    *) fail "unknown option: $1 (see --help)" ;;
  esac
done
[[ "$rate" =~ ^([0-9]+([.][0-9]*)?|[.][0-9]+)$ && ! "$rate" =~ ^0*\.?0*$ ]] || fail '--rate must be positive'
[[ "$action" == run || ${#custom[@]} -eq 0 ]] || fail 'custom commands require run mode'
if [[ "$action" != run ]]; then
  [[ -z "$bag_path$model_path$params_path$profile_path$output_path" ]] || fail '--bag, --model, --params, --profile and --output require run mode'
fi
# Docker --mount parses comma-separated fields. Preserve spaces with Bash arrays.
for path in "$repo_dir" "$bag_path" "$model_path" "$params_path" "$profile_path" "$output_path"; do
  [[ "$path" != *,* ]] || fail 'mount paths containing commas are not supported'
done
if [[ -n "$bag_path" ]]; then
  [[ -e "$bag_path" ]] || fail "bag not found: $bag_path"
  bag_path="$(realpath -e -- "$bag_path")"
fi
if [[ -n "$model_path" ]]; then
  [[ -f "$model_path" && -r "$model_path" ]] || fail "model not readable: $model_path"
  model_path="$(realpath -e -- "$model_path")"
fi
if [[ -n "$params_path" ]]; then
  [[ -f "$params_path" && -r "$params_path" ]] || fail "parameters not readable: $params_path"
  params_path="$(realpath -e -- "$params_path")"
fi
if [[ -n "$profile_path" ]]; then
  [[ -f "$profile_path" && -r "$profile_path" ]] || fail "profile not readable: $profile_path"
  profile_path="$(realpath -e -- "$profile_path")"
fi
if [[ -z "$output_path" ]]; then
  output_path="$repo_dir/output/run-$(date -u +%Y%m%dT%H%M%SZ)-$$"
fi
output_path="$(realpath -m -- "$output_path")"
if [[ "$action" == run && ${#custom[@]} -eq 0 ]]; then
  [[ ! -e "$output_path" ]] || fail "output already exists: $output_path"
fi
show() { printf '%q ' "$@"; printf '\n'; }
if [[ "$dry_run" == false ]]; then
  command -v docker >/dev/null || fail 'Docker is required'
  docker info >/dev/null
fi
if [[ "$build" == true ]]; then
  build_command=(docker buildx bake -f docker/docker-bake.hcl --load runtime)
  if [[ "$dry_run" == true ]]; then
    printf 'cd %q\n' "$repo_dir"
    show env "SFM_IMAGE=$image" "${build_command[@]}"
  else
    docker buildx version >/dev/null
    (cd -- "$repo_dir" && SFM_IMAGE="$image" "${build_command[@]}")
  fi
fi
[[ "$action" != build ]] || exit 0
run_command=(docker run --pull=never --rm --init --stop-timeout 30
  --user "$(id -u):$(id -g)" --env HOME=/tmp --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}")
if [[ "$device" == cuda ]]; then
  run_command+=(--gpus all --env NVIDIA_DRIVER_CAPABILITIES=compute,utility)
fi
if [[ "$action" == smoke ]]; then
  run_command+=(--network none "$image" ros2 run sfm smoke_test.py --millimetres --with-model --device "$device")
else
  run_command+=(--network host --ipc host)
  if [[ -n "$bag_path" ]]; then
    run_command+=(--mount "type=bind,source=$bag_path,target=/input/bag,readonly")
  fi
  if [[ -n "$model_path" ]]; then
    run_command+=(--mount "type=bind,source=$model_path,target=/models/segmentation.pt,readonly")
  fi
  if [[ -n "$params_path" ]]; then
    run_command+=(--mount "type=bind,source=$params_path,target=/config/params.yaml,readonly")
  fi
  if [[ -n "$profile_path" ]]; then
    run_command+=(--mount "type=bind,source=$profile_path,target=/config/profile.yaml,readonly")
  fi
  if [[ "$action" == shell ]]; then
    if [[ -t 0 && -t 1 ]]; then run_command+=(-it); fi
    run_command+=("$image" bash --norc)
  elif [[ ${#custom[@]} -gt 0 ]]; then
    run_command+=("$image" "${custom[@]}")
  else
    output_parent="$(dirname -- "$output_path")"
    if [[ "$dry_run" == false ]]; then mkdir -p -- "$output_parent"; fi
    run_command+=(--mount "type=bind,source=$output_parent,target=/output")
    run_command+=("$image" sfm-run --device "$device" --rate "$rate"
      --output "/output/$(basename -- "$output_path")")
    if [[ -n "$bag_path" ]]; then run_command+=(--bag /input/bag); fi
    if [[ -n "$model_path" ]]; then run_command+=(--model /models/segmentation.pt); fi
    if [[ -n "$params_path" ]]; then run_command+=(--params /config/params.yaml); fi
    if [[ -n "$profile_path" ]]; then run_command+=(--profile /config/profile.yaml); fi
    if [[ "$dry_run" == false ]]; then printf 'Saving this run to %s\n' "$output_path"; fi
  fi
fi
if [[ "$dry_run" == true ]]; then show "${run_command[@]}"; else exec "${run_command[@]}"; fi
