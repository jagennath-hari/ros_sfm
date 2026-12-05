# Building and running the container stack

Use `./run.sh` from the repository root; it also works when invoked by absolute
path from another directory. See `./run.sh --help` and the root README for inputs.

## Build graph

`docker buildx bake -f docker/docker-bake.hcl --load runtime` connects:

1. `Dockerfile.base:runtime` -> `Dockerfile.ros2:runtime`.
2. `Dockerfile.base:devel` -> `Dockerfile.ros2:devel` -> `Dockerfile:builder`.
3. `Dockerfile:runtime` starts from ROS runtime and copies `/ws/install` from builder.

Named Bake contexts supply the `sfm_base_*` and `sfm_ros2_*` inputs. A standalone
`docker build -f docker/Dockerfile .` cannot resolve that graph; use the launcher
or Bake. Rebuilding application code reuses the expensive base/dependency layers.
To build just a shared layer with a reusable local tag:

```bash
docker buildx bake -f docker/docker-bake.hcl --load ros2-devel \
  --set ros2-devel.tags=ros-sfm:jazzy-cuda-devel
```

Base images are the NVIDIA CUDA 12.8.1 cuDNN Ubuntu 24.04 runtime/development pair,
pinned by digest. PyTorch 2.7.1 cu128 is shared at the same path in both stages;
its C++11 ABI is checked during the build. The CUDA toolkit stays in the builder.
A configured architecture list permits compilation without an attached GPU;
prebuilt PyTorch kernels retain their own GPU architecture support.

The final image contains only installed application artifacts on top of runtime
libraries. ROS Debian packages can themselves include headers, but the runtime
does not inherit the development compiler/toolkit or workspace build/source trees.

## Configuration

Bake variables can be supplied as environment variables:

| Variable | Default | Purpose |
| --- | --- | --- |
| `SFM_IMAGE` | `ros-sfm:jazzy-cuda` | Final local image tag, also used by `run.sh` |
| `TORCH_FLAVOR` | `cu128` | Matching PyTorch wheel variant |
| `TORCH_VERSION` | `2.7.1` | PyTorch version, shared by Python exporter and C++ node |
| `CUDA_RUNTIME_IMAGE` | Pinned NVIDIA runtime image | Runtime base override |
| `CUDA_DEVEL_IMAGE` | Pinned NVIDIA development image | Builder base override |

The supported default GPU combination is pinned. Treat overrides as a new
configuration requiring build/runtime validation. An NVIDIA host driver and
[NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
are host prerequisites; they are not installed inside the image.

For CPU CI with smaller Ubuntu bases:

```bash
TORCH_FLAVOR=cpu CUDA_RUNTIME_IMAGE=ubuntu:24.04 CUDA_DEVEL_IMAGE=ubuntu:24.04 \
  SFM_IMAGE=ros-sfm:ci ./run.sh build
SFM_IMAGE=ros-sfm:ci ./run.sh smoke --cpu --no-build
```

For CPU execution of the normal CUDA image, simply use `./run.sh --cpu`.
The normal GPU smoke check is `./run.sh smoke --no-build`; it performs actual
CUDA model inference and must fail if the GPU is inaccessible.

## Runtime lifecycle

`run.sh` invokes `sfm-run` inside the image. The supervisor initializes CUDA when
requested, starts one component container, loads the profile's TF tree, adapters and mapper
with intra-process communication enabled, then starts optional bag playback. It propagates player/mapper failures, stops child process groups
on Ctrl-C/SIGTERM, and calls and checks the mapper's export service before exiting. Docker's stop signal
is SIGINT and its grace period is 30 seconds. Inputs are read-only mounts;
outputs use the calling user's UID/GID. Containers are removed after exit.

Default startup waits for input; it does not download data or launch LiDAR SLAM.
The selected RTK-SLAM recording still requires the camera/depth adapter described
in `docs/dataset-selection.md` before it is a usable end-to-end demo.

Unit checks for launcher parsing, mounts, literal argument handling and errors:

```bash
python3 -m unittest discover -s docker/test -p 'test_*.py'
```

Local validation of the default CUDA stack passed: the image build and three
mapping unit cases, six launcher checks, CPU and CUDA TorchScript smoke checks,
and final-image playback/shutdown/profile/error checks. The final runtime was also
checked for resolved shared libraries, non-root execution, and absence of the
workspace source/build trees and CUDA compiler. These checks use synthetic data;
they do not establish real-dataset mapping accuracy.

Dataset/topic/TF profiles are passed with `--profile path.yaml`. See
`docs/components-and-profiles.md` for calibration direction, plugin extensions and
the boundaries of intra-process communication.
