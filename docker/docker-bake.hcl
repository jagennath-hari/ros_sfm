variable "SFM_NATIVE_ARCH" { default = "OFF" }
variable "SFM_ENABLE_IPO" { default = "ON" }
variable "SFM_CUDA_FAST_MATH" { default = "OFF" }
variable "SFM_IMAGE" { default = "ros-sfm:jazzy-cuda" }
variable "TORCH_FLAVOR" { default = "cu134" }
variable "TORCH_VERSION" { default = "2.15.0" }
variable "BUILD_JOBS" { default = "auto" }
variable "SFM_BUILD_TESTING" { default = "OFF" }
variable "SFM_WITH_TENSORRT" { default = "ON" }
variable "LIDARSLAM_REVISION" { default = "3175cbddcad86cf5fd68dc8d6c7b5415620eaf53" }
variable "CUDA_RUNTIME_IMAGE" {
  default = "nvcr.io/nvidia/tensorrt:26.10-py3@sha256:5dc4ec725eef8a76c32358f3a5b2de11c474402973c4abf9554cf233d002b704"
}
variable "CUDA_DEVEL_IMAGE" {
  default = "nvcr.io/nvidia/tensorrt:26.10-py3@sha256:5dc4ec725eef8a76c32358f3a5b2de11c474402973c4abf9554cf233d002b704"
}
group "default" { targets = ["runtime"] }
target "base-runtime" {
  context = "."
  dockerfile = "docker/Dockerfile.base"
  target = "runtime"
  args = {
    CUDA_RUNTIME_IMAGE = CUDA_RUNTIME_IMAGE
    CUDA_DEVEL_IMAGE = CUDA_DEVEL_IMAGE
    TORCH_FLAVOR = TORCH_FLAVOR
    TORCH_VERSION = TORCH_VERSION
  }
}
target "base-devel" {
  inherits = ["base-runtime"]
  target = "devel"
}
target "ros2-runtime" {
  context = "."
  dockerfile = "docker/Dockerfile.ros2"
  target = "runtime"
  contexts = { sfm_base_runtime = "target:base-runtime" }
}
target "ros2-devel" {
  context = "."
  dockerfile = "docker/Dockerfile.ros2"
  target = "devel"
  contexts = { sfm_base_devel = "target:base-devel" }
}
target "slam-devel" {
  context = "."
  dockerfile = "docker/Dockerfile.slam"
  target = "devel"
  contexts = { sfm_ros2_devel = "target:ros2-devel" }
  args = { LIDARSLAM_REVISION = LIDARSLAM_REVISION, BUILD_JOBS = BUILD_JOBS }
}
target "slam-runtime" {
  context = "."
  dockerfile = "docker/Dockerfile.slam"
  target = "runtime"
  contexts = {
    sfm_ros2_devel = "target:ros2-devel"
    sfm_ros2_runtime = "target:ros2-runtime"
  }
  args = { LIDARSLAM_REVISION = LIDARSLAM_REVISION, BUILD_JOBS = BUILD_JOBS }
}
target "models-runtime" {
  context = "."
  dockerfile = "docker/Dockerfile.models"
  contexts = { sfm_slam_runtime = "target:slam-runtime" }
  args = { SFM_WITH_TENSORRT = SFM_WITH_TENSORRT, TORCH_FLAVOR = TORCH_FLAVOR }
}
target "runtime" {
  context = "."
  dockerfile = "docker/Dockerfile"
  target = "runtime"
  contexts = {
    sfm_models_runtime = "target:models-runtime"
    sfm_slam_devel = "target:slam-devel"
  }
  args = { SFM_NATIVE_ARCH = SFM_NATIVE_ARCH, SFM_ENABLE_IPO = SFM_ENABLE_IPO, SFM_CUDA_FAST_MATH = SFM_CUDA_FAST_MATH, SFM_BUILD_TESTING = SFM_BUILD_TESTING, BUILD_JOBS = BUILD_JOBS, SFM_WITH_TENSORRT = SFM_WITH_TENSORRT }
  tags = [SFM_IMAGE]
}
