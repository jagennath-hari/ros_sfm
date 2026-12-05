# Semantic Structure From Motion for Depth Cameras (ros_sfm)

ROS 2 Jazzy port of the semantic RGB-D mapper. The ROS 1 implementation remains
on the `semantic_sfm` branch. This branch accepts rectified RGB, registered metric
depth, camera calibration and external odometry; it does not estimate poses or depth.
The mapper and calibrated TF tree are ROS 2 C++ components. Dataset profiles wire
inputs and optional adapters without changing mapper code.

<p float="center">
  <img src="assets/camera_feed1.gif" width="400" height="350" />
  <img src="assets/semantic_cloud.gif" width="400" height="350" />
</p>

The images above are from the original ROS 1 demo. They are not ROS 2 validation results.

## Docker quick start

Run everything through the repository's Bash launcher:

```bash
./run.sh build
./run.sh smoke --cpu --no-build
# Map a prepared recording, using CUDA for the supplied segmentation model:
./run.sh --bag ./data/prepared_bag --model ./models/segmentation.pt --params ./my_params.yaml
```

The default stack is **Ubuntu 24.04, NVIDIA CUDA 12.8.1, PyTorch 2.7.1 cu128,
and ROS 2 Jazzy**. It uses separate NVIDIA CUDA runtime/development images pinned
by digest, with matching Python and C++ PyTorch libraries. The image can also run
on CPU with `--cpu`; that flag does not rebuild or replace the CUDA image.

Docker with Buildx/Bake is required. GPU execution also needs a working NVIDIA
host driver and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
The script passes `--gpus all` for GPU runs and checks CUDA initialization inside
the container. It does not install or modify host drivers. CUDA 12.8/PyTorch GPU
compatibility must be checked on the machine that will run the demo.

| File | Stages and purpose |
| --- | --- |
| `docker/Dockerfile.base` | NVIDIA CUDA runtime + PyTorch; separate CUDA development stage with compiler/toolkit |
| `docker/Dockerfile.ros2` | Jazzy runtime dependencies and separate ROS build dependencies |
| `docker/Dockerfile` | Compile/test in `builder`; copy only the installed workspace into `runtime` |
| `docker/docker-bake.hcl` | Connect stages across files and load `ros-sfm:jazzy-cuda` locally |
| `run.sh` | Build, mount inputs/outputs, select CPU/GPU, and start the system |

The final application image excludes the source, build and test-result trees and
does not inherit the development image's compilers or CUDA toolkit. Base and ROS
layers remain cached when only application sources change. PyTorch and the ROS
repository bootstrap are versioned; apt/transitive Python dependencies are not
fully locked yet. Pin the final built image digest for the external demo handoff.

Useful commands:

```bash
./run.sh --help
./run.sh --cpu                         # Wait for externally published RGB-D/poses
./run.sh smoke --no-build              # Test CUDA inference on a working GPU host
./run.sh shell --cpu --no-build        # Open the runtime environment
./run.sh --cpu --no-build --dry-run     # Inspect commands without writes or Docker calls
./run.sh --cpu --no-build -- ros2 launch sfm semantic_sfm.launch.py --show-args
```

The smoke check uses synthetic RGB-D, calibrated TF and poses. It exports a tiny
test model, then checks labels, point coordinates and saved PCD/TUM/JSON outputs.
It is not a trained model or a real-data demonstration. Runtime image smoke tests
also catch libraries that are present in the builder but missing after packaging.

CI exercises the same graph using `TORCH_FLAVOR=cpu` and Ubuntu base-image
overrides because hosted runners do not have GPUs. The default graph uses NVIDIA
images and CUDA wheels; `./run.sh smoke` must pass on the eventual GPU demo host.

## Dataset profiles and components

Use `./run.sh --profile ./my_dataset.yaml --bag ./data/prepared_bag --cpu` to load
the profile's TF tree, optional adapters and mapper into one component container.
`sfm` owns mapping, `sfm_frames` owns configured static extrinsics, and
`sfm_bringup` owns profile validation and composition. Co-located components have
intra-process communication enabled; external bag/SLAM processes still use ROS
middleware transport.

See [the profile format and TF conventions](docs/components-and-profiles.md).
A generic profile reuses externally published TF. A synthetic test profile is
provided for checks; no guessed RTK-SLAM calibration is installed.

## Mapping your ROS 2 data

The mapper needs:

- Rectified RGB images convertible to `bgr8`.
- Depth registered to the RGB optical frame and pixel grid: `32FC1` in metres or
  `16UC1` in millimetres. Sparse depth is accepted; zero, invalid and out-of-range
  pixels are skipped.
- `CameraInfo` with matching resolution/frame and rectified intrinsics in `P`.
- `nav_msgs/msg/Odometry`, with the pose expressed in `header.frame_id` and the
  tracked body identified by `child_frame_id`.
- Calibrated TF from that tracked body to the RGB optical frame. The node composes
  the body pose with the camera extrinsic; it does not substitute identity for missing TF.

Use the defaults in [sfm/config/default.yaml](sfm/config/default.yaml) as the
starting point for a local parameter file. Set `pixel_stride: 1` for sparse
LiDAR-projected depth to avoid throwing away most valid pixels.

Start the mapper and prepared bag together:

```bash
./run.sh --cpu --bag ./data/prepared_bag --profile ./my_dataset.yaml --output ./output/run01
```

Add `--model ./models/segmentation.pt` and omit `--cpu` for CUDA segmentation.
Input bag, parameters and model mounts are read-only. The script mounts only the
output parent directory writable and runs as your host UID/GID. Paths with spaces
are supported; comma-containing mount paths are refused.

The container loads each component successfully before starting playback
(default rate 0.5). When the bag finishes, it lets callbacks drain, stops the mapper
gracefully and checks the mapper's export service result. Ctrl-C also stops playback and requests
map export. A failed mapper or player returns a nonzero exit code. Without `--bag`,
the mapper waits for external topics until stopped.

For external publishers, use the same `ROS_DOMAIN_ID` as the launcher. The
mapper uses sensor-data QoS for inputs and reliable transient-local outputs.
`CameraInfo` is cached rather than synchronized with every image. RGB, depth and
odometry use approximate synchronization with a configurable maximum stamp span
(`sync_slop`, default 0.05 s). This initial port uses the matched pose directly;
it does not interpolate odometry. The reported rejection count covers rejected
synchronized callbacks, not messages dropped before synchronization.

Each run uses a fresh output directory and receives
`map.pcd` (XYZ/RGB/label), `trajectory.tum` (camera optical poses), and `run.json`
(processed/rejected callback counts, map point count, capacity and segmentation flags).
An existing output directory is refused. The default is a new timestamped
subdirectory under `output/`. Forced termination does not export results.

With no model configured, the mapper runs a geometry baseline with label 0 for every
point. To enable segmentation, pass `--model /path/to/weights.pt` to `run.sh`.
The TorchScript model must accept RGB float tensors `[1,3,H,W]`, normalized by
ImageNet mean/std, and return a logits tensor `[1,C,H,W]` with up to 256 classes.
Lower-resolution output labels are resized with nearest-neighbour sampling.
This preprocessing now uses RGB; re-export older models if they were trained on BGR.
The launcher selects CUDA by default and explicitly selects `device:=cpu` with
`--cpu`. The model must have been exported with a compatible PyTorch version.

Published topics:

| Topic | Type | Meaning |
| --- | --- | --- |
| `/sfm/cloud` | `sensor_msgs/msg/PointCloud2` | Accumulated voxel map with RGB and integer labels |
| `/sfm/trajectory` | `nav_msgs/msg/Path` | Camera optical poses in the odometry world frame |
| `/sfm/MapGraph` | `sfm/msg/MapGraph` | Pose list; no optimizer or loop edges |

`/sfm/save_map` is a `std_srvs/srv/Trigger` service. Profiles can remap these
outputs and the service; the default inputs are relative generic topic names.

Map storage is capped by `max_voxels`. Each voxel retains its most recent
observation, preserving the integer class ID. `max_frames` bounds stored poses.
World-frame changes or backwards timestamps require a new run. Loop-closure
corrections to earlier poses do not rebuild the map yet; compare complete
fixed trajectories by replaying each into a fresh mapper.

Custom message fields use ROS 2 names: `map_to_odom`, `poses_id`, `from_id`, `to_id`.
The graph's `map_to_odom` is identity because cloud and poses use the same world frame.

## Dataset and LiDAR SLAM integration

The selected integration target is **RTK-SLAM Construction Hall Sequence 2**.
See [the dataset decision and remaining integration work](docs/dataset-selection.md).
The container currently validates the ROS 2 mapping baseline with synthetic data.
It does not bundle a real dataset, trained weights, the LiDAR SLAM dependency,
or the RTK-SLAM camera/depth adapter yet. No real-data accuracy is claimed.

## Native build

On a ROS 2 Jazzy Ubuntu 24.04 development host, install the dependencies listed in
`docker/install-ros2.sh` (development mode) and a C++11-ABI-compatible LibTorch
distribution (or the matching PyTorch wheel). Set `CMAKE_PREFIX_PATH` to its CMake package location
as shown in `docker/Dockerfile.base`, source ROS, then run from this repository:

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release -DSFM_WITH_TORCH=ON
source install/setup.bash
colcon test
colcon test-result --verbose
ros2 run sfm smoke_test.py
```

BSD-3-Clause; see [LICENSE](LICENSE) and [CITATION.cff](CITATION.cff).
