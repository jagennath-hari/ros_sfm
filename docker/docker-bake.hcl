variable "SFM_IMAGE" { default = "ros-sfm:jazzy-cuda" }
variable "TORCH_FLAVOR" { default = "cu134" }
variable "TORCH_VERSION" { default = "2.15.0" }
variable "BUILD_JOBS" { default = "auto" }
variable "SFM_BUILD_TESTING" { default = "OFF" }
variable "LIDARSLAM_REVISION" { default = "3175cbddcad86cf5fd68dc8d6c7b5415620eaf53" }
variable "CUDA_RUNTIME_IMAGE" {
  default = "nvidia/cuda:13.4.3-cudnn-runtime-ubuntu24.04@sha256:534ea2e94fd17f053b4422d094f50a43a7e75a03240c4b89cbe9ad42085ec1c3"
}
variable "CUDA_DEVEL_IMAGE" {
  default = "nvidia/cuda:13.4.3-cudnn-devel-ubuntu24.04@sha256:f2d23b75391766a02175908d3fa1c2afee9849aa13d09326d71649de2b33cfe9"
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
target "runtime" {
  context = "."
  dockerfile = "docker/Dockerfile"
  target = "runtime"
  contexts = {
    sfm_slam_runtime = "target:slam-runtime"
    sfm_slam_devel = "target:slam-devel"
  }
  args = { SFM_BUILD_TESTING = SFM_BUILD_TESTING, BUILD_JOBS = BUILD_JOBS }
  tags = [SFM_IMAGE]
}
