# Semantic Structure From Motion for Depth Cameras (ros_sfm)

ROS 2 Jazzy port of the semantic RGB-D mapper. The ROS 1 implementation is
available at the [pre-port revision](https://github.com/jagennath-hari/ros_sfm/tree/b331738f1e4de294f01f1e65ee62ba08118185a3).
This branch accepts rectified RGB, registered metric
depth, camera calibration and external odometry. The default demo supplies these
from live LiDAR SLAM and a calibrated camera/LiDAR projection adapter.
The mapper and calibrated TF tree are ROS 2 C++ components. Dataset profiles wire
inputs and optional adapters without changing mapper code.

<p float="center">
  <img src="assets/camera_feed1.gif" width="400" height="350" />
  <img src="assets/semantic_cloud.gif" width="400" height="350" />
</p>

The images above are from the original ROS 1 demo. They are not ROS 2 validation results.

## Docker quick start

Use a Linux host with Git, curl, util-linux (`flock`), and Docker Engine with the
Buildx plugin. GPU execution needs a compatible NVIDIA driver and NVIDIA Container
Toolkit configured for Docker. For automatic RViz on a desktop, install `xauth`
and run from the logged-in X11/XWayland session. No host ROS, CUDA toolkit, Python
environment or Hugging Face account is needed. See the
[host setup checklist](docker/README.md#first-run-prerequisites).

Clone this ROS 2 branch and run the launcher:

```bash
git clone --recurse-submodules --branch feat/ros2-jazzy-cuda-components \
  https://github.com/jagennath-hari/ros_sfm.git
cd ros_sfm
./run.sh
```

The launcher also initializes missing submodules if you cloned without
`--recurse-submodules`. It uses the recorded commits, without modifying upstream
source. Do not run the launcher with `sudo`; give your user Docker access first.

Other launch options:

```bash
# Model checkpoints download publicly; no HF approval is needed:
./run.sh
# Geometry/calibration baseline without downloading models:
./run.sh --baseline
# CPU alternative, or slower playback on a machine that cannot keep up:
./run.sh --cpu --rate 0.5
# Add your trained TorchScript segmentation model:
./run.sh --model ./models/segmentation.pt
```

The launcher checks its prerequisites, initializes pinned Git submodules, builds
the Docker stages, and verifies GPU access before downloading the dataset.
It downloads **RTK-SLAM Construction Hall 2** (10.7 GB) and its published
calibration if absent, verifies SHA-256 checksums, prepares missing FP16 engines,
and starts bag playback after every component loads. Interrupted downloads resume;
verified files and Docker build
layers are reused. Use `--data-dir /path/to/cache` to choose the dataset disk.

Choose another recording with a trial name:

| Command | Recording | Download |
| --- | --- | ---: |
| `./run.sh trial1` | Construction Hall 2 (current default) | 10.7 GB |
| `./run.sh trial2` | Construction Hall 1 | 13.2 GB |
| `./run.sh trial3` | Stadtgarten 2, outdoor park and underpass | 16.8 GB |
| `./run.sh trial4` | Stadtgarten 1, longer outdoor route | 30.3 GB |

These are four sequences from the same public benchmark and calibrated sensor
rig. `./run.sh list-datasets` lists their canonical dataset names, bag durations
and exact download sizes. Only the selected sequence downloads into its own
`data/<dataset-name>` cache. Docker layers and GPU engines are shared across trials;
`./run.sh trial3 --no-build` skips building after the image has been updated once.
RViz2 opens automatically on a local desktop. Each run gets a fresh
`output/run-trialN-<timestamp>-<pid>` directory with its sequence recorded in
`profile.yaml` and `pipeline.json`. See [dataset details](docs/dataset-selection.md)
for validation status and a comparison procedure.
Allow additional disk space for Docker images, build cache and output maps.

On a Linux X11/XWayland desktop, RViz2 opens automatically when the first map
and platform pose arrive. The default view follows the platform with an upright
camera, showing the single map cloud, trajectory, TF frame axes/names and
rectified RGB. GPU mode colors persistent feature groups; geometry mode shows RGB.
Sparse depth is an optional display, disabled initially to keep the view clear.
The fixed frame comes from the map header, the follow frame comes from
`Odometry.child_frame_id`, and topics come from the active dataset profile.
In the Views panel, double-click **Map overview** for a fixed world view or
**Follow platform** to resume tracking. In the Map display, switch Color Transformer
between RGB8, FeatureRegions and Intensity (select `semantic_confidence`,
`observation_count` or `query_score`). Enable **LiDAR alignment** to inspect
projected depth against image edges.

The map stays visible after playback finishes and map exports complete. Close
RViz2 or press Ctrl-C to exit; closing RViz2 during playback stops and exports a
partial run. Use `--headless` for unattended runs. `--viz` explicitly requires a
local display and reports a missing display before downloading or building.
Machines without a local display run headless automatically. The Docker image
includes RViz2, so no host ROS or RViz installation is required. Desktop X11
authentication needs the host's `xauth` utility when an authority file is used.

RKO-LIO, graph SLAM, camera/LiDAR registration and semantic mapping run
concurrently in one ROS 2 component container with intra-process communication.
The container uses **Cyclone DDS** (`rmw_cyclonedds_cpp`) for communication between
processes, including the bag player and RViz2. Its bundled configuration requests
larger socket buffers and writer watermarks for image/point-cloud traffic.
See [DDS settings and host buffer limits](docker/README.md#cyclone-dds-and-large-messages).
Playback defaults to 1×; keeping up depends on the host. The camera is rectified
to 800×600 and every second LiDAR scan supplies registered sparse reference depth
(about 5 Hz). The GPU demo adds causal **Depth Pro 2 Small with TensorRT FP16**,
retaining valid measurements and filling valid gaps with lower-weight predictions.
Use `--depth-source input` to retain the earlier sparse-depth pipeline. See
[depth preparation, units and provenance](sfm_perception/DEPTH.md).
Predicted geometry now requires multi-view confirmation. Persistent regions,
proximity edges and conservative merges are described in the
[surface fusion and scene graph guide](sfm/FUSION.md).
GPU runs use pretrained **SAM3-LiteText-S1-16 + SigLIP 2 with TensorRT FP16**.
Automatic point-grid masks require no semantic class list. The mapper fuses region
embeddings across geometrically consistent observations, keeping compact feature
references in one map cloud. Repeated mask/geometry evidence reconciles surface
regions into reversible object groups. The default FeatureRegions view colors
surface regions; ObjectRegions and RGB8 remain available for inspection. The first run
downloads pinned weights and prepares GPU-specific engines in `models/cache`;
subsequent runs verify and reuse them. All checkpoints download anonymously;
no Hugging Face approval or token is required. `--baseline` or `--cpu` selects
geometry with label zero; `--model` selects the existing TorchScript backend.
See [model preparation, CUDA buffer transport and feature exports](sfm_perception/README.md)
and [Depth Pro 2](sfm_perception/DEPTH.md).
To query the running feature map from another terminal:

```bash
./run.sh --no-build -- sfm-query-map --text 'fire extinguisher'
```

Select Intensity / `query_score` in RViz. Changing the query reuses the stored
features and engines. Saved maps include `region_features.f32`, `object_features.f32` and `features.yaml`;
keep those files with `map.pcd`.

The default stack is **Ubuntu 24.04, NVIDIA CUDA 13.4.3, TensorRT 11.4.0.106,
PyTorch 2.15.0 cu134, and ROS 2 Jazzy**. Both base stages use the pinned NVIDIA
TensorRT 26.10 image, with matching Python and C++ PyTorch libraries. The image can also run
on CPU with `--cpu`; that flag does not rebuild or replace the CUDA image.

Docker with Buildx/Bake is required. GPU execution also needs a working NVIDIA
host driver and the [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html).
The script passes `--gpus all` and `NVIDIA_DRIVER_CAPABILITIES=all` for GPU runs and checks CUDA initialization inside
the container. It does not install or modify host drivers. CUDA 13.4.3/PyTorch GPU
compatibility must be checked on the machine that will run the demo.
The stable [PyTorch 2.15 CUDA wheels](https://download.pytorch.org/whl/cu134/torch/)
use CUDA 13.4; model export and the optional TorchScript backend retain that wheel.
See [version selection and driver requirements](docker/README.md#configuration).

| File | Stages and purpose |
| --- | --- |
| `docker/Dockerfile.base` | Pinned NVIDIA TensorRT base + PyTorch; runtime and development stages |
| `docker/Dockerfile.ros2` | Jazzy runtime dependencies and separate ROS build dependencies |
| `docker/Dockerfile.slam` | Build the pinned upstream LiDAR SLAM components; collect their runtime libraries |
| `docker/Dockerfile.models` | Install pinned LiteText/SigLIP 2 export tooling; no checkpoint downloads during build |
| `docker/Dockerfile` | Compile the application in `builder`; copy its installed workspace into `runtime` |
| `docker/docker-bake.hcl` | Connect stages across files and load `ros-sfm:jazzy-cuda` locally |
| `run.sh` | Build, mount inputs/outputs, select CPU/GPU, and start the system |

The final application image excludes application source, build and test-result
trees. The NVIDIA TensorRT base retains its toolkit/compiler for first-use
engine tooling. Base and ROS
layers remain cached when only application sources change. PyTorch and the ROS
repository bootstrap are versioned; apt/transitive Python dependencies are not
fully locked yet. Pin the final built image digest for the external demo handoff.

Compilation uses `nproc` compiler jobs inside the builder. Override it with
`BUILD_JOBS=8 ./run.sh` if you want a smaller build budget. Package builds run
in dependency order, each using that compiler budget. SLAM package selection
includes all local dependencies of RKO-LIO and graph SLAM, including the upstream
plugin helper required by colcon. Normal builds do not run tests.

Application targets use Release `-O3`, supported C++ link-time optimization and
CUDA device vectorization / ptxas optimization. Portable CPU code is the default.
For an image used only on the build machine, enable CPU instruction tuning with
`SFM_NATIVE_ARCH=ON ./run.sh build`. `SFM_ENABLE_IPO=OFF` disables link-time
optimization. `SFM_CUDA_FAST_MATH=ON` enables approximate math only in the
image/region preprocessing kernels; geometry and depth validity checks retain
IEEE NaN/Inf handling. The defaults do not use `-Ofast`.

Useful commands:

```bash
./run.sh --help
./run.sh --viz                        # Require RViz2; automatic on a local desktop
./run.sh --headless                   # Export and exit after playback, without a window
./run.sh --dds-config ./docker/cyclonedds.xml  # Optional DDS XML override
./run.sh --external --cpu              # Wait for externally published RGB-D/poses
./run.sh build                        # Build without downloading the dataset
./run.sh prepare-models               # Prepare cached FP16 engines without dataset playback
./run.sh --baseline                   # Geometry and alignment checks without model access
./run.sh --no-build                   # Reuse the built image; verify/download dataset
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
overrides plus `SFM_WITH_TENSORRT=OFF` because hosted runners do not have GPUs. The default graph uses NVIDIA
images and CUDA wheels; `./run.sh smoke` must pass on the eventual GPU demo host.

## Dataset profiles and components

Use `./run.sh --profile ./my_dataset.yaml --bag ./data/prepared_bag --cpu` to load
the profile's TF tree, optional adapters and mapper into one component container.
`sfm` owns mapping, `sfm_frames` owns configured static extrinsics, and
`sfm_bringup` owns profile validation and composition. `sfm_adapters` supplies the
camera/LiDAR projection component. Co-located components have intra-process
communication enabled; external bag/SLAM processes still use ROS
middleware transport.

See [the profile format and TF conventions](docs/components-and-profiles.md).
A generic profile reuses externally published TF. A synthetic test profile is
provided for checks. The RTK-SLAM demo generates its profile from the downloaded
publisher calibration and saves that profile with each run.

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
(default rate 1.0). When the bag finishes, it lets callbacks drain, stops the mapper
gracefully and checks the mapper's export service result. Ctrl-C also stops playback and requests
map export. A failed mapper or player returns a nonzero exit code. Use `--external`
to wait for external topics until stopped.

For external publishers, use the same `ROS_DOMAIN_ID` as the launcher. The
container's middleware is Cyclone DDS; select `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`
in an external ROS environment to use the same implementation. The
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

The direct mapper defaults to geometry with label 0. The GPU launcher configures
the composed SAM3-LiteText/SigLIP 2 path automatically. For the optional earlier
TorchScript backend, pass `--model /path/to/weights.pt` to `run.sh`.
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

The default dataset (`trial1`) is **RTK-SLAM Construction Hall Sequence 2**. The
other three RTK-SLAM recordings are available as `trial2` through `trial4`. See
[dataset sources, calibration and limitations](docs/dataset-selection.md).
[Ryohei's `lidar_slam`](https://github.com/rsasaki0109/lidar_slam) is a Git
submodule at `external/lidar_slam`, pinned to `3175cbddcad86cf5fd68dc8d6c7b5415620eaf53`.
Its nested RKO-LIO and NDT dependencies are initialized recursively by `run.sh`.
For a fresh checkout, `git clone --recurse-submodules` also initializes them.
No upstream files are modified.

The mapper anchors observations in `/rko_lio/odometry` and consumes the SLAM
backend's `/modified_path`. Optimized poses trigger background replay of cached
RGB-D and semantic observations, rebuilding geometry and region associations in
`map`. Neural inference is reused. Revisions preserve region identity where
observation evidence supports it, including region merges and splits. See
[loop-closure reconstruction](sfm/RECONSTRUCTION.md).

On exit, including Ctrl-C, the launcher generates Matplotlib PNG/PDF figures in
`plots/`. For the RTK-SLAM trials it compares platform positions against the
publisher's independent surveyed checkpoints, using explicitly reported SE(3)
alignment. Error statistics and matched checkpoint rows are saved as JSON/CSV.
The report also evaluates cached predicted depth against measured depth and
the final reconstructed cloud against sampled measured points, with Chamfer
distance and precision/recall/F-score curves. These are explicitly labelled
sensor agreement because the reference measurements also participate in fusion.
See [plots, ground truth and evaluation conventions](docs/evaluation.md).

The demo exports under `output/run-*/`:

- `semantic_map/`: `map.pcd`, camera `trajectory.tum`, and `run.json` counts.
- `semantic_map/view.rviz`: profile-specific view configuration when RViz2 is used.
- `semantic_map/observations/`: compressed replay history and timestamp index.
- `semantic_map/current`: atomic pointer to a complete map/scene revision;
  the usual artifact filenames link through it.
- `lidar_slam/`: upstream map bundle, optimized submap trajectory and pose graph.
- `profile.yaml`: calibrated component configuration used for this run.
- `pipeline.json`: upstream revision, playback rate, model presence and completion status.

The composed GPU pipeline has been built and exercised on short real-image
streams, including depth, semantics, temporal fusion and exports. Full-sequence
depth accuracy and wall-clock performance still need evaluation on the target
host. RViz2 desktop forwarding has not been exercised for this depth-enabled image.

## Native build

On a ROS 2 Jazzy Ubuntu 24.04 development host, install the dependencies listed in
`docker/install-ros2.sh` (development mode) and a C++11-ABI-compatible LibTorch
distribution (or the matching PyTorch wheel). The mapper uses C++20 for the
current PyTorch headers. Initialize the submodules and
install their dependencies with rosdep as shown in `docker/Dockerfile.slam`.
Set `CMAKE_PREFIX_PATH` to PyTorch's CMake package location
as shown in `docker/Dockerfile.base`, source ROS, then run from this repository:

```bash
colcon build --packages-up-to sfm_bringup --cmake-args -DCMAKE_BUILD_TYPE=Release -DSFM_WITH_TORCH=ON -DGRAPH_BASED_SLAM_ENABLE_3D_BBS=OFF
source install/setup.bash
colcon test --packages-select sfm sfm_frames sfm_bringup
colcon test-result --verbose
ros2 run sfm smoke_test.py
```

BSD-3-Clause; see [LICENSE](LICENSE) and [CITATION.cff](CITATION.cff).
