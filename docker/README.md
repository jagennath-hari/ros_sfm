# Building and running the container stack

Use `./run.sh` from the repository root; it also works when invoked by absolute
path from another directory. See `./run.sh --help` and the root README for inputs.

## First-run prerequisites

The tested GPU host is Linux x86-64 with an NVIDIA RTX A6000. Install the host
prerequisites once; the launcher does not change drivers, install Docker, or need
a host ROS/CUDA/Python environment:

- Git, curl and util-linux (`flock`). Ubuntu/Debian desktops can install these
  and RViz display authentication with `sudo apt-get install git curl util-linux xauth`.
- [Docker Engine with the Buildx plugin](https://docs.docker.com/engine/install/ubuntu/),
  running and accessible by your normal user. Check `docker info` and
  `docker buildx version`; do not launch the demo through `sudo`.
- For GPU mode, a compatible NVIDIA host driver and the
  [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
  configured for Docker. Check `nvidia-smi`. The launcher also checks an actual
  CUDA allocation inside the built container before downloading a recording.
- Internet access for the initial public Git, apt, Python, NVIDIA image, model
  and dataset downloads. No Hugging Face token is required.
- Disk space for the selected recording (default 10.7 GB), Docker images/build
  cache, FP16 model assets and per-run observation journals. The journal's default
  64 GiB setting is a limit, not a preallocation. Larger sequences need more room.

For RViz, run from your local X11/XWayland desktop with `xauth` available.
Otherwise use `./run.sh --headless`; a host without a local display selects this
automatically. `--cpu` skips GPU devices and pretrained model preparation while
retaining the geometry pipeline. Host prerequisites still apply.

From a fresh checkout of this branch, the only application command is
`./run.sh`. Recursive cloning is supported, and a non-recursive clone also works:
the launcher initializes every submodule declared in `.gitmodules`, at its
recorded commit. It then builds the image, checks GPU access, downloads/verifies
the selected recording/calibration, prepares missing model assets, and starts
the composed pipeline. A missing local image with `--no-build`, a missing Buildx
plugin, or failed CUDA access is reported before a large recording download.

## Source and checkpoint dependencies

| Component | Source/deployment dependency | Weight download |
| --- | --- | --- |
| LiDAR odometry/graph SLAM | `external/lidar_slam`, including its nested submodules | None |
| Automatic masks | `external/efficientsam3` | Pinned public SAM3-LiteText checkpoint from Hugging Face |
| Region/image/text embeddings | Pinned `transformers` package | Pinned `google/siglip2-base-patch16-256` checkpoint from Hugging Face |
| Dense depth | `external/depth_pro_2` | Pinned public Apple Depth Pro 2 Small checkpoint |
| Surveyed checkpoint reference | `external/rtk_slam_eval` | CSV/calibration bundled during Docker build |

There is no OpenCLIP source or package dependency. SAM's own tokenizer still
needs `ftfy` and `regex`, which are explicitly pinned. The MobileCLIP text
backbone inside the upstream LiteText implementation is vendored by EfficientSAM3;
it does not require the OpenCLIP repository. SigLIP 2 exports through Transformers;
JAX and `big_vision` are not runtime dependencies.

`runtime-requirements.txt` is the shared source of NumPy/SciPy/Matplotlib pins for
CPU reports and GPU tooling. `model-requirements.txt` includes it and adds the
export dependencies. Checkpoints are downloaded at startup, not during the
Docker build. The default persistent host cache is `models/cache/`; change it
with `--model-cache`. Verified compatible engines are reused on later runs.

## Build graph

`docker buildx bake -f docker/docker-bake.hcl --load runtime` connects:

1. `Dockerfile.base:runtime` -> `Dockerfile.ros2:runtime` -> `Dockerfile.slam:runtime`.
2. `Dockerfile.base:devel` -> `Dockerfile.ros2:devel` -> `Dockerfile.slam:devel` -> `Dockerfile:builder`.
3. `Dockerfile.models` installs pinned export tooling on the SLAM runtime.
4. `Dockerfile:runtime` starts from the model runtime and copies `/ws/install` from builder.

Named Bake contexts supply the `sfm_base_*`, `sfm_ros2_*` and `sfm_slam_*` inputs. A standalone
`docker build -f docker/Dockerfile .` cannot resolve that graph; use the launcher
or Bake. Rebuilding application code reuses the expensive base/dependency layers.
To build just a shared layer with a reusable local tag:

```bash
docker buildx bake -f docker/docker-bake.hcl --load ros2-devel \
  --set ros2-devel.tags=ros-sfm:jazzy-cuda-devel
```

Both base stages use NVIDIA TensorRT 26.10, pinned by manifest digest. It contains
Ubuntu 24.04, CUDA 13.4.3, and TensorRT 11.4.0.106. PyTorch 2.15.0 cu134 is shared at
the same path in both stages; its C++11 ABI is checked during the build.
A configured architecture list permits compilation without an attached GPU;
prebuilt PyTorch kernels retain their own GPU architecture support.

The final image contains installed application artifacts on top of runtime
libraries. `Dockerfile.slam` uses upstream's library-dependency collector to
install the apt packages needed by its compiled artifacts. ROS Debian packages
can themselves include headers, but the runtime
does not inherit workspace build/source trees. The NGC base itself retains its
compiler/toolkit. See [FP16 preparation and GPU buffer ownership](../sfm_perception/README.md)
and [causal Depth Pro 2](../sfm_perception/DEPTH.md).

FP16 conversion uses ONNX Runtime with shape inference enabled so sensitive
operators such as LayerNormalization retain matching FP32 inputs and parameters.
The vision adapter exports explicit ONNX Attention (opset 23), avoiding an
inaccurate TensorRT fusion of the primitive attention graph on the RTX A6000.
Full ONNX type checking runs before assets are cached. Converter versions and
exporter code are part of the cache identity, so incompatible older exports are
refreshed automatically; compatible completed engines are reused.

Shell and custom-command modes mount the repository's `output/` at `/output`,
just like normal runs, so saved reports can be regenerated from inside the image.
Use `--cpu` for offline Matplotlib reporting; it requires no GPU. With an explicit
`--output /path/to/run`, its parent directory supplies that mount instead.

NVIDIA's image also bundles libraries such as HPC-X/UCX outside apt. Our
`slam_runtime.py` adapter records their resolved paths and SHA-256 checksums
instead of trying to install nonexistent Debian package names. The final SLAM
runtime stage checks those exact files and reruns dependency resolution over
the installed binaries. Missing libraries, changed bundled libraries, and
unaccounted-for dependencies fail the image build. The audit is saved in
`/opt/lidar_slam/share/integration/runtime-libraries.json`; the upstream collector
and submodule files remain unchanged. This packaging check follows compilation,
so fixing it preserves the cached SLAM build layer.

## Configuration

Bake variables can be supplied as environment variables:

| Variable | Default | Purpose |
| --- | --- | --- |
| `SFM_IMAGE` | `ros-sfm:jazzy-cuda` | Final local image tag, also used by `run.sh` |
| `TORCH_FLAVOR` | `cu134` | Matching PyTorch wheel variant |
| `TORCH_VERSION` | `2.15.0` | PyTorch version, shared by Python exporter and C++ node |
| `BUILD_JOBS` | `auto` | Compiler jobs per package; `auto` runs `nproc` inside the builder |
| `SFM_BUILD_TESTING` | `OFF` | Opt into existing application tests during the image build; CI sets `ON` |
| `SFM_WITH_TENSORRT` | `ON` | Build CUDA perception and install model tooling; CPU-only CI sets `OFF` |
| `CUDA_RUNTIME_IMAGE` | Pinned NVIDIA runtime image | Runtime base override |
| `CUDA_DEVEL_IMAGE` | Pinned NVIDIA development image | Builder base override |

The supported default GPU combination is pinned. Treat overrides as a new
configuration requiring build/runtime validation. An NVIDIA host driver and
[NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
are host prerequisites; they are not installed inside the image.

Version selection was checked on 2026-12-05. The selected NGC image pairs
TensorRT 11.4.0.106 with CUDA 13.4.3. Stable PyTorch 2.15.0 Linux/Python 3.12
wheels use the same CUDA 13.4 release family; Python and LibTorch retain that
same wheel version. See [NVIDIA's container release notes](https://docs.nvidia.com/deeplearning/frameworks/container-release-notes/index.html).
The mapper uses C++20, required by the
current PyTorch headers. Sources:
[NVIDIA CUDA archive](https://developer.nvidia.com/cuda-toolkit-archive),
[published PyTorch wheels](https://download.pytorch.org/whl/cu134/torch/),
[PyTorch C++ requirements](https://github.com/pytorch/pytorch/blob/v2.15.0/torch/csrc/api/include/torch/all.h).

Check the intended GPU host against the selected NGC/CUDA 13.4.3 driver requirements
before the demo handoff; this integration has not qualified older-driver minor
compatibility paths.
See [NVIDIA's driver compatibility table](https://docs.nvidia.com/cuda/cuda-toolkit-release-notes/index.html#cuda-driver).
The new GPU wheels support Turing (`sm_75`) and newer architectures; older GPUs
need a different stack or CPU execution. See the
[PyTorch GPU support notice](https://dev-discuss.pytorch.org/t/notice-cuda-12-6-wheels-will-no-longer-be-published-from-pytorch-2-15-drops-maxwell-pascal-volta/3432).

ROS repository bootstrap is pinned to `ros2-apt-source` 1.3.0. ROS, OpenCV, PCL
and their dependencies come from the current Ubuntu Noble/Jazzy apt repositories.
These libraries stay compatible with Jazzy's prebuilt packages rather than
being independently replaced with upstream source builds. Jazzy's supported
Ubuntu platform remains 24.04; see
[REP 2000](https://github.com/ros-infrastructure/rep/blob/master/rep-2000.rst#jazzy-jalisco-may-2024-may-2029).

Both SLAM and application compilation use `sfm-build`, which sets CMake and Make
parallelism to `nproc`. `BUILD_JOBS` overrides this, including in direct Bake
invocations. One package compiles at a time, so its compiler jobs share one
budget rather than multiplying package and compiler concurrency:

```bash
./run.sh build                       # nproc compiler jobs
BUILD_JOBS=8 ./run.sh build          # cap compiler jobs
```

SLAM uses `--packages-up-to rko_lio graph_based_slam` so colcon includes the full
local dependency closure. In particular, the upstream loader declares a
dependency on `lidarslam_fake_registration_plugins`; colcon needs that package's
environment even with `BUILD_TESTING=OFF`. The helper is built without running
tests, and no upstream files are edited. The earlier explicit package list
omitted it and caused the reported missing `package.sh` error. PCL deprecation
and CMake policy warnings in that log were not the build failure.

For CPU CI with smaller Ubuntu bases:

```bash
SFM_WITH_TENSORRT=OFF TORCH_FLAVOR=cpu CUDA_RUNTIME_IMAGE=ubuntu:24.04 CUDA_DEVEL_IMAGE=ubuntu:24.04 \
  SFM_IMAGE=ros-sfm:ci ./run.sh build
SFM_IMAGE=ros-sfm:ci ./run.sh smoke --cpu --no-build
```

For CPU execution of the normal CUDA image, simply use `./run.sh --cpu`.
The normal GPU smoke check is `./run.sh smoke --no-build`; it performs actual
CUDA model inference and must fail if the GPU is inaccessible.

## Cyclone DDS and large messages

Both ROS development and runtime stages install `ros-jazzy-rmw-cyclonedds-cpp`
and default to `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` with
`CYCLONEDDS_URI=file:///etc/ros/cyclonedds.xml`. The launcher explicitly selects
these settings for all modes, including shell and smoke. Bag playback, the
component container, the supervisor and RViz2 inherit the same middleware.
`sfm-run` prints the loaded RMW identifier and records it in the demo's
`pipeline.json`.

The bundled [cyclonedds.xml](cyclonedds.xml) uses automatic interface selection,
multicast participant discovery and unicast bulk data. A localhost peer also
supports discovery without multicast, including the isolated smoke container.
It requests 8 MiB receive/send socket buffers and configures adaptive writer
watermarks with a 1 MiB low mark, 8 MiB initial high mark and 32 MiB maximum high
mark. Packet and fragment sizes retain Cyclone's defaults. These are starting
settings for the large samples in this demo, not benchmarked throughput claims.
The XML was validated against the official
[Cyclone DDS 0.10.5 schema](https://github.com/eclipse-cyclonedds/cyclonedds/blob/0.10.5/etc/cyclonedds.xsd).

Override network interfaces, peers or buffer settings without rebuilding:

```bash
./run.sh --dds-config /absolute/path/to/cyclonedds.xml
```

The override is mounted read-only at the same configuration path. Normal runs
already use host networking. Co-located C++ components retain intra-process
communication; DDS handles traffic to other processes. The CUDA perception path
also shares device buffers through a TypeAdapter, independently of DDS. CPU
image/mapper boundaries still transfer data. This does not enable Iceoryx shared
memory or guarantee real-time speed.

Socket buffer requests remain subject to the host's kernel limits. The launcher
does not change sysctls. Check the host with:

```bash
sysctl net.core.rmem_max net.core.wmem_max
```

For each limit below 8 MiB, the corresponding optional tuning command is:

```bash
sudo sysctl -w net.core.rmem_max=8388608
sudo sysctl -w net.core.wmem_max=8388608
```

Only raise limits that are below this value; keep any higher existing limits.
These changes last until reboot. See the
[RMW large-sample guidance](https://github.com/ros2/rmw_cyclonedds/tree/jazzy#performance-recommendations)
and [Linux socket buffer limits](https://docs.kernel.org/admin-guide/sysctl/net.html#rmem-max).
The configuration accepts available buffers if the larger request is capped.
Actual throughput still depends on serialization, readers, inference and host
resources; the full pipeline has not yet been benchmarked with this configuration.

External ROS publishers/CLI tools should use the same domain ID. To select the
same middleware on a host with its Cyclone RMW package installed:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export ROS_DOMAIN_ID=0
```

Restart a previously running ROS CLI daemon with `ros2 daemon stop` after changing
its middleware. Other machines may need their own interface/peer configuration.

## Desktop visualization

`./run.sh` automatically enables RViz2 for a local Linux X11 or XWayland
desktop (`DISPLAY` and its Unix socket must be available). `--viz` makes this a
requirement; `--headless` disables it. Build, shell, smoke and custom-command
modes do not open a viewer. Plain Wayland sessions need XWayland; SSH display
forwarding and Docker Desktop on macOS/Windows are not configured by this launcher.

The image includes `ros-jazzy-rviz2` and Mesa. The launcher mounts the X11 socket
read-only and, when available, copies only the selected display's Xauthority
cookie into a private temporary file using the host's `xauth` utility. That file
is mounted read-only and removed when Docker exits. It does not change `xhost`
access rules. Run from your logged-in desktop session without `sudo` so the
display and authentication environment are available.

GPU runs expose all GPUs with `--gpus all` and enable all NVIDIA driver
capabilities with `NVIDIA_DRIVER_CAPABILITIES=all`, following
[NVIDIA's driver-capability configuration](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/docker-specialized.html).
The runtime image also defaults to `NVIDIA_DRIVER_CAPABILITIES=all`.
`--cpu` uses Mesa software rendering for RViz2 and does not request GPU devices.

RViz2 starts after the first valid map and tracked-body odometry arrive, using
the map message's world frame. Its orbit camera follows `Odometry.child_frame_id`
while keeping its orientation upright. RKO-LIO supplies the required
`odom -> imu_link` TF in the demo; other pose sources must supply their own
world-to-body TF for following. No frame name is assumed by the view generator.
The installed layout is `sfm_bringup/rviz/mapping.rviz`; the supervisor writes a copy
with the active profile's topics to the mapper output directory as `view.rviz`.
TF remappings and simulation time also follow the profile and bag playback.
The RGB cloud and path use reliable transient-local QoS; image displays use
best-effort volatile QoS. TF shows frame axes and names with link arrows hidden.
Sparse depth and the region overlay are disabled initially, and the Time panel is
omitted. Saved **Follow platform** and **Map overview** views let you
switch between tracking and a fixed world view.

After playback, exports complete and RViz2 stays open for inspection. Closing
the window or pressing Ctrl-C stops the remaining processes. Closing it during
playback stops the player and exports the partial map. A viewer failure returns
an error after attempting to export available data. Without `--viz`, direct
`sfm-run` use remains headless; automatic desktop detection belongs to `run.sh`.

## Runtime lifecycle

`run.sh` invokes `sfm-run` inside the image. The supervisor initializes CUDA when
requested, starts one component container, loads the profile's TF tree, adapters and mapper
with intra-process communication enabled, then starts optional bag playback. It propagates player/mapper failures, stops child process groups
on Ctrl-C/SIGTERM, and calls and checks the mapper's export service before exiting.
The dataset profile also requests upstream `/map_save` and checks that the
expected export files exist. Docker's stop signal is SIGINT; the launcher allows
360 seconds for queued processing and exports. Inputs are read-only mounts;
outputs use the calling user's UID/GID. Containers are removed after exit.
An early interrupted run with one SLAM submap can legitimately export an empty
`pose_graph.g2o`: there are no active optimization edges yet. The supervisor
accepts this only when the bundle declares one submap and zero loop edges and
contains exactly one valid optimized pose. Missing maps/trajectories and empty
graphs for larger runs remain failures.

Default `./run.sh` initializes the declared submodules, builds the image, verifies
CUDA access, downloads or verifies Construction Hall 2 and its calibration,
prepares missing models, then starts concurrent online SLAM and mapping.
`--no-build` skips image compilation. `build`, `shell`, `smoke`, explicit prepared
`--bag` runs and `--external` skip dataset download. See
`docs/dataset-selection.md` for inputs, cache checksums and calibration direction.

Unit checks for launcher parsing, mounts, literal argument handling and errors:

```bash
python3 -m unittest discover -s docker/test -p 'test_*.py'
```

Runtime checks cover composition, automatic playback, Ctrl-C export, report
generation, corrected-pose reference placement and error propagation. Launcher
checks also verify that missing images, Buildx and CUDA access fail before dataset
downloads. These checks do not establish reconstruction accuracy or qualify every
GPU/driver/display combination. Normal runs do not invoke smoke checks or unit
tests. Dataset evaluation conventions are documented in
[the evaluation guide](../docs/evaluation.md).

Dataset/topic/TF profiles are passed with `--profile path.yaml`. See
`docs/components-and-profiles.md` for calibration direction, plugin extensions and
the boundaries of intra-process communication.
