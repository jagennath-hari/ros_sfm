#!/usr/bin/env bash
set -euo pipefail
repo_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "$repo_dir/scripts/download_dataset.sh"
usage() {
  cat <<'HELP'
Usage: ./run.sh [run|build|smoke|shell|prepare-models] [options] [-- command ...]
       ./run.sh <trial1|trial2|trial3|trial4> [options]
       ./run.sh list-datasets

Initialize pinned submodules, build the CUDA -> Jazzy -> LiDAR SLAM -> application
stages, download/cache the selected recording, and run all components live.
  --dataset NAME    Demo dataset (default: rtk-slam-construction2)
  --data-dir PATH   Dataset cache (default: data/<dataset-name>)
  --list-datasets   List trial names, recordings, durations and download sizes
  --external        Wait for external registered RGB-D/poses; skip dataset download
  --viz             Require and open RViz2 (automatic on a local X11/XWayland desktop)
  --headless        Disable automatic RViz2 startup
  --cpu             Run on CPU; keep the same CUDA-capable image
  --no-build        Reuse the local image (default: build before running)
  --bag PATH        Replay a prepared ROS 2 bag after the mapper is ready
  --model PATH      Mount TorchScript segmentation weights read-only
  --baseline        Run RGB geometry without SAM3-LiteText / SigLIP 2
  --semantic-config PATH  Automatic mask proposal settings YAML
  --depth-source MODE  auto, input, or depthpro2 (auto: dense depth for the GPU demo)
  --depth-config PATH  Depth Pro 2 dimensions/history/reliability YAML
  --model-cache PATH  Persistent FP16 model/engine cache (default: models/cache)
  --profile PATH    Dataset topic/TF/component profile YAML (read-only)
  --params PATH     Optional mapper ROS 2 parameter YAML (read-only)
  --dds-config PATH Optional Cyclone DDS XML override (read-only)
  --output PATH     Fresh run directory (default under output/, labeled by trial/time)
  --rate NUMBER     Bag playback rate (default: 1.0)
  --dry-run         Print commands without Docker calls or directory creation
  -h, --help        Show help

Examples:
  ./run.sh                         # download, build, run live and open RViz2 on desktop
  ./run.sh trial2                   # Construction Hall 1; download only this recording
  ./run.sh trial3 --no-build        # Stadtgarten 2; reuse image and model engines
  ./run.sh trial4 --rate 0.5        # Stadtgarten 1; longer outdoor route
  ./run.sh --headless              # run without a visualization window
  ./run.sh --cpu                   # same pipeline without GPU inference
  ./run.sh build
  ./run.sh smoke --cpu
  ./run.sh --bag ./data/prepared_bag --model ./models/segmentation.pt
  ./run.sh --external --cpu --params ./my_params.yaml
  ./run.sh shell --cpu --no-build
  ./run.sh --cpu --no-build -- ros2 launch sfm semantic_sfm.launch.py --show-args

Requires Docker with Buildx/Bake. GPU execution requires a working NVIDIA
host driver and NVIDIA Container Toolkit. No host ROS installation is needed.
All container processes use Cyclone DDS, with a bundled large-message profile.
Compilation uses nproc compiler jobs by default; set BUILD_JOBS=N to override.
GPU demos use SAM3-LiteText + SigLIP 2 and causal Depth Pro 2 FP16 by default.
--depth-source input preserves supplied sparse/RGB-D depth.
First launch downloads pinned weights, exports FP16 ONNX and builds engines on
your GPU; later runs reuse verified cached assets. The checkpoints are public:
no Hugging Face approval, account, or token is required.
Explicit --bag runs use your prepared RGB-D bag. The default demo generates
registered RGB-D from camera + deskewed LiDAR while online SLAM is running.
RViz2 uses your local X11/XWayland display and stays open after playback to
inspect the result. Close RViz2 or press Ctrl-C to export and stop the system.
HELP
}
fail() { printf 'run.sh: %s\n' "$*" >&2; exit 2; }
need_value() { [[ $# -ge 2 && -n "$2" ]] || fail "$1 requires a value"; }
action=run
device=cuda
build=true
build_jobs="${BUILD_JOBS:-auto}"
dry_run=false
bag_path= model_path= params_path= profile_path= output_path= dds_config_path=
semantic_config_path=
depth_config_path=
depth_source=auto
model_cache="$repo_dir/models/cache"
baseline=false
rate=1.0
dataset=
trial=
data_dir=
external=false
visualization=auto
open_rviz=false
display_auth=
display_auth_temp=
image="${SFM_IMAGE:-ros-sfm:jazzy-cuda}"
custom=()
if [[ $# -gt 0 ]]; then
  case "$1" in
    run|build|smoke|shell|prepare-models) action="$1"; shift ;;
    trial[1-4]) dataset="$1"; shift ;;
    list-datasets) list_rtk_datasets; exit 0 ;;
  esac
fi
while [[ $# -gt 0 ]]; do
  case "$1" in
    --cpu) device=cpu; shift ;;
    --dataset) need_value "$@"; [[ -z "$dataset" ]] || fail 'Select a trial or --dataset only once'; dataset="$2"; shift 2 ;;
    --list-datasets) list_rtk_datasets; exit 0 ;;
    --data-dir) need_value "$@"; data_dir="$2"; shift 2 ;;
    --external) external=true; shift ;;
    --viz) visualization=on; shift ;;
    --headless) visualization=off; shift ;;
    --no-build) build=false; shift ;;
    --dry-run) dry_run=true; shift ;;
    --bag) need_value "$@"; bag_path="$2"; shift 2 ;;
    --model) need_value "$@"; model_path="$2"; shift 2 ;;
    --baseline) baseline=true; shift ;;
    --depth-source) need_value "$@"; depth_source="$2"; shift 2 ;;
    --depth-config) need_value "$@"; depth_config_path="$2"; shift 2 ;;
    --semantic-config) need_value "$@"; semantic_config_path="$2"; shift 2 ;;
    --model-cache) need_value "$@"; model_cache="$2"; shift 2 ;;
    --profile) need_value "$@"; profile_path="$2"; shift 2 ;;
    --params) need_value "$@"; params_path="$2"; shift 2 ;;
    --dds-config) need_value "$@"; dds_config_path="$2"; shift 2 ;;
    --output) need_value "$@"; output_path="$2"; shift 2 ;;
    --rate) need_value "$@"; rate="$2"; shift 2 ;;
    -h|--help) usage; exit 0 ;;
    --) shift; custom=("$@"); break ;;
    *) fail "unknown option: $1 (see --help)" ;;
  esac
done
semantics=baseline
if [[ "$device" == cuda && "$baseline" == false && -z "$model_path" ]]; then semantics=sam3-siglip2; fi
if [[ -n "$semantic_config_path" && "$semantics" != sam3-siglip2 ]]; then fail '--semantic-config requires GPU SAM3-LiteText / SigLIP 2 mode'; fi
[[ "$depth_source" == auto || "$depth_source" == input || "$depth_source" == depthpro2 ]] || fail '--depth-source must be auto, input, or depthpro2'
if [[ "$device" == cpu ]]; then
  [[ "$depth_source" != depthpro2 ]] || fail 'Depth Pro 2 TensorRT requires GPU mode'
  depth_source=input
fi
if [[ -n "$depth_config_path" ]]; then
  [[ "$depth_source" != input ]] || fail '--depth-config requires Depth Pro 2 mode'
  depth_source=depthpro2
fi
if [[ "$action" == prepare-models && ( "$device" != cuda || ( "$semantics" != sam3-siglip2 && "$depth_source" == input ) ) ]]; then fail 'No GPU model backend selected for preparation'; fi
if [[ "$build" == true && "$build_jobs" != auto && ! "$build_jobs" =~ ^[1-9][0-9]*$ ]]; then
  fail 'BUILD_JOBS must be auto or a positive integer'
fi
[[ "$rate" =~ ^([0-9]+([.][0-9]*)?|[.][0-9]+)$ && ! "$rate" =~ ^0*\.?0*$ ]] || fail '--rate must be positive'
[[ "$action" == run || ${#custom[@]} -eq 0 ]] || fail 'custom commands require run mode'
if [[ "$action" != run ]]; then
  [[ -z "$bag_path$model_path$params_path$profile_path$output_path" ]] || fail '--bag, --model, --params, --profile and --output require run mode'
fi
if [[ "$action" == build && -n "$dds_config_path" ]]; then
  fail '--dds-config configures runtime; use run, smoke or shell mode'
fi
if [[ "$external" == true && -n "$dataset" ]]; then fail '--external cannot be combined with --dataset'; fi
if [[ "$action" == run && ${#custom[@]} -eq 0 && "$external" == false && -z "$bag_path$profile_path" ]]; then
  dataset="${dataset:-rtk-slam-construction2}"
fi
if [[ -n "$dataset" && ( -n "$bag_path$profile_path" || "$action" != run || ${#custom[@]} -gt 0 ) ]]; then
  fail '--dataset cannot be combined with an explicit bag/profile, custom command, or another mode'
fi
if [[ -n "$dataset" ]]; then
  dataset_row="$(rtk_dataset_row "$dataset")" || fail "Unknown trial or dataset: $dataset (see list-datasets)"
  IFS=$'\t' read -r trial dataset sequence dataset_title dataset_duration dataset_bytes rest <<< "$dataset_row"
fi
data_dir="${data_dir:-$repo_dir/data/${dataset:-rtk-slam-construction2}}"
if [[ "$visualization" == on && ( "$action" != run || ${#custom[@]} -gt 0 ) ]]; then
  fail '--viz requires a normal run, without a custom command'
fi
if [[ "$action" == run && ${#custom[@]} -eq 0 && "$visualization" != off ]]; then
  if [[ "${DISPLAY:-}" =~ ^(:|unix:|unix/:)([0-9]+)(\.[0-9]+)?$ ]] &&
     [[ -S "/tmp/.X11-unix/X${BASH_REMATCH[2]}" ]]; then
    open_rviz=true
    display_auth="${XAUTHORITY:-${HOME:-}/.Xauthority}"
    if [[ ! -f "$display_auth" || ! -r "$display_auth" ]]; then display_auth=; fi
    if [[ -n "$display_auth" ]]; then display_auth="$(realpath -e -- "$display_auth")"; fi
  elif [[ "$visualization" == on ]]; then
    fail '--viz needs a local X11/XWayland DISPLAY and its /tmp/.X11-unix socket. Use --headless on a server.'
  else
    printf 'No local X11/XWayland display found; running headless.\n'
  fi
fi
data_dir="$(realpath -m -- "$data_dir")"
model_cache="$(realpath -m -- "$model_cache")"
# Docker --mount parses comma-separated fields. Preserve spaces with Bash arrays.
for path in "$repo_dir" "$bag_path" "$model_path" "$params_path" "$profile_path" "$output_path" "$data_dir" "$display_auth" "$dds_config_path" "$model_cache" "$semantic_config_path" "$depth_config_path"; do
  [[ "$path" != *,* ]] || fail 'mount paths containing commas are not supported'
done
if [[ -n "$depth_config_path" ]]; then
  [[ -f "$depth_config_path" && -r "$depth_config_path" ]] || fail "depth config not readable: $depth_config_path"
  depth_config_path="$(realpath -e -- "$depth_config_path")"
fi
if [[ -n "$semantic_config_path" ]]; then
  [[ -f "$semantic_config_path" && -r "$semantic_config_path" ]] || fail "semantic config not readable: $semantic_config_path"
  semantic_config_path="$(realpath -e -- "$semantic_config_path")"
fi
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
if [[ -n "$dds_config_path" ]]; then
  [[ -f "$dds_config_path" && -r "$dds_config_path" ]] || fail "DDS configuration not readable: $dds_config_path"
  dds_config_path="$(realpath -e -- "$dds_config_path")"
fi
if [[ -z "$output_path" ]]; then
  output_path="$repo_dir/output/run-${trial:+$trial-}$(date -u +%Y%m%dT%H%M%SZ)-$$"
fi
output_path="$(realpath -m -- "$output_path")"
if [[ "$action" == run && ${#custom[@]} -eq 0 ]]; then
  [[ ! -e "$output_path" ]] || fail "output already exists: $output_path"
fi
show() { printf '%q ' "$@"; printf '\n'; }
if [[ "$dry_run" == false ]]; then
  command -v docker >/dev/null || fail 'Docker is required'
  docker info >/dev/null || fail 'Cannot access the Docker daemon. Start Docker and allow your user to run docker without sudo.'
  if [[ "$build" == true ]]; then
    command -v git >/dev/null || fail 'Git is required to initialize the pinned submodules'
    docker buildx version >/dev/null || fail 'Docker Buildx with Bake is required; install the docker-buildx-plugin'
  else
    docker image inspect "$image" >/dev/null 2>&1 || fail "Image $image is not available locally. Run ./run.sh build first or omit --no-build."
  fi
  if [[ -n "$dataset" ]]; then
    command -v curl >/dev/null || fail 'curl is required for dataset downloads'
    command -v flock >/dev/null || fail 'flock (util-linux) is required for dataset downloads'
  fi
  if [[ "$open_rviz" == true && -n "$display_auth" ]]; then
    command -v xauth >/dev/null || fail 'xauth is required for desktop authentication; install xauth or use --headless'
  fi
fi
if [[ "$build" == true ]]; then
  if [[ "$dry_run" == true ]]; then
    show git -C "$repo_dir" submodule update --init --recursive --depth 1
  else
    git -C "$repo_dir" submodule update --init --recursive --depth 1
    export LIDARSLAM_REVISION="$(git -C "$repo_dir/external/lidar_slam" rev-parse HEAD)"
  fi
  build_command=(docker buildx bake -f docker/docker-bake.hcl --load runtime)
  if [[ "$dry_run" == true ]]; then
    printf 'cd %q\n' "$repo_dir"
    show env "SFM_IMAGE=$image" "BUILD_JOBS=$build_jobs" "${build_command[@]}"
  else
    (cd -- "$repo_dir" && SFM_IMAGE="$image" BUILD_JOBS="$build_jobs" "${build_command[@]}")
  fi
fi
[[ "$action" != build ]] || exit 0
if [[ "$action" == run && ${#custom[@]} -eq 0 && "$device" == cuda ]]; then
  gpu_check=(docker run --pull=never --rm --network none --gpus all
    --user "$(id -u):$(id -g)" --env HOME=/tmp --env NVIDIA_DRIVER_CAPABILITIES=all
    "$image" python -c 'import torch; assert torch.cuda.is_available(), "CUDA unavailable; check the host NVIDIA driver and NVIDIA Container Toolkit"; torch.empty(1, device="cuda"); print("CUDA ready:", torch.cuda.get_device_name(0))')
  if [[ "$dry_run" == true ]]; then
    show "${gpu_check[@]}"
  else
    "${gpu_check[@]}" || fail 'GPU preflight failed before dataset download. Check the NVIDIA driver/container toolkit, or select --cpu.'
  fi
fi
if [[ -n "$dataset" ]]; then
  if [[ "$dry_run" == true ]]; then
    printf 'Download or verify %s (%s bytes) and calibration in %q\n' "$dataset_title" "$dataset_bytes" "$data_dir"
  else
    printf 'Selected %s: %s (%s; %s bytes).\n' "$trial" "$dataset_title" "$dataset_duration" "$dataset_bytes"
    download_rtk_slam "$dataset" "$data_dir"
  fi
fi
if [[ "$open_rviz" == true && -n "$display_auth" ]]; then
  if [[ "$dry_run" == true ]]; then
    printf 'Prepare a temporary Xauthority copy for the selected display (cookie values are never printed).\n'
    display_auth=/tmp/ros-sfm-xauth-dry-run
  else
    display_auth_temp="$(mktemp /tmp/ros-sfm-xauth.XXXXXX)"
    trap 'rm -f -- "$display_auth_temp"' EXIT
    # Match inside Docker's hostname namespace without changing host X access.
    # Copy only this display's cookie; the temporary file remains mode 0600.
    xauth -f "$display_auth" nlist "$DISPLAY" | sed 's/^..../ffff/' |
      xauth -f "$display_auth_temp" nmerge -
    [[ -s "$display_auth_temp" ]] || fail 'No Xauthority entry found for DISPLAY; check your desktop session or use --headless'
    display_auth="$display_auth_temp"
  fi
fi
run_command=(docker run --pull=never --rm --init --stop-timeout 360
  --user "$(id -u):$(id -g)" --env HOME=/tmp --env "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
  --env RMW_IMPLEMENTATION=rmw_cyclonedds_cpp --env CYCLONEDDS_URI=file:///etc/ros/cyclonedds.xml)
if [[ -n "$dds_config_path" ]]; then
  run_command+=(--mount "type=bind,source=$dds_config_path,target=/etc/ros/cyclonedds.xml,readonly")
fi
if [[ "$device" == cuda ]]; then
  run_command+=(--gpus all --env NVIDIA_DRIVER_CAPABILITIES=all)
fi
if [[ "$open_rviz" == true ]]; then
  run_command+=(--env "DISPLAY=$DISPLAY" --env QT_QPA_PLATFORM=xcb --env QT_X11_NO_MITSHM=1
    --mount type=bind,source=/tmp/.X11-unix,target=/tmp/.X11-unix,readonly)
  if [[ -n "$display_auth" ]]; then
    run_command+=(--env XAUTHORITY=/tmp/ros-sfm.Xauthority
      --mount "type=bind,source=$display_auth,target=/tmp/ros-sfm.Xauthority,readonly")
  fi
  if [[ "$device" == cpu ]]; then run_command+=(--env LIBGL_ALWAYS_SOFTWARE=1); fi
fi
if [[ "$action" == smoke ]]; then
  run_command+=(--network none "$image" ros2 run sfm smoke_test.py --millimetres --with-model --device "$device")
else
  run_command+=(--network host --ipc host)
  if [[ "$semantics" == sam3-siglip2 || ( "$device" == cuda && "$depth_source" != input ) ]]; then
    if [[ "$dry_run" == false ]]; then mkdir -p -- "$model_cache"; fi
    run_command+=(--mount "type=bind,source=$model_cache,target=/models/cache")
    if [[ -n "$semantic_config_path" ]]; then
      run_command+=(--mount "type=bind,source=$semantic_config_path,target=/config/semantic-automatic.yaml,readonly")
    fi
  fi
  if [[ -n "$depth_config_path" ]]; then
    run_command+=(--mount "type=bind,source=$depth_config_path,target=/config/depth.yaml,readonly")
  fi
  if [[ -n "$dataset" ]]; then
    run_command+=(--mount "type=bind,source=$data_dir,target=/input/dataset,readonly")
  fi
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
  if [[ "$action" == run || "$action" == shell ]]; then
    output_parent="$(dirname -- "$output_path")"
    if [[ "$dry_run" == false ]]; then mkdir -p -- "$output_parent"; fi
    run_command+=(--mount "type=bind,source=$output_parent,target=/output")
  fi
  if [[ "$action" == prepare-models ]]; then
    run_command+=("$image" sfm-prepare-assets --cache /models/cache)
    if [[ "$semantics" != sam3-siglip2 ]]; then run_command+=(--skip-semantics); fi
    if [[ "$depth_source" == input ]]; then run_command+=(--skip-depth); fi
    if [[ -n "$semantic_config_path" ]]; then run_command+=(--semantic-config /config/semantic-automatic.yaml); fi
    if [[ -n "$depth_config_path" ]]; then run_command+=(--depth-config /config/depth.yaml); fi
  elif [[ "$action" == shell ]]; then
    if [[ -t 0 && -t 1 ]]; then run_command+=(-it); fi
    run_command+=("$image" bash --norc)
  elif [[ ${#custom[@]} -gt 0 ]]; then
    run_command+=("$image" "${custom[@]}")
  else
    run_command+=("$image" sfm-run --device "$device" --rate "$rate"
      --output "/output/$(basename -- "$output_path")" --semantics "$semantics" --depth-source "$depth_source")
    if [[ -n "$depth_config_path" ]]; then run_command+=(--depth-config /config/depth.yaml); fi
    if [[ -n "$semantic_config_path" ]]; then run_command+=(--semantic-config /config/semantic-automatic.yaml); fi
    if [[ "$open_rviz" == true ]]; then run_command+=(--viz); fi
    if [[ -n "$dataset" ]]; then
      run_command+=(--dataset "$dataset" --bag /input/dataset/bag --calibration /input/dataset/calib.yaml)
    fi
    if [[ -n "$bag_path" ]]; then run_command+=(--bag /input/bag); fi
    if [[ -n "$model_path" ]]; then run_command+=(--model /models/segmentation.pt); fi
    if [[ -n "$params_path" ]]; then run_command+=(--params /config/params.yaml); fi
    if [[ -n "$profile_path" ]]; then run_command+=(--profile /config/profile.yaml); fi
    if [[ "$dry_run" == false ]]; then printf 'Saving this run to %s\n' "$output_path"; fi
  fi
fi
if [[ "$dry_run" == true ]]; then
  show "${run_command[@]}"
elif [[ -n "$display_auth_temp" ]]; then
  "${run_command[@]}"
else
  exec "${run_command[@]}"
fi
