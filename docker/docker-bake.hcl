variable "SFM_IMAGE" { default = "ros-sfm:jazzy-cuda" }
variable "TORCH_FLAVOR" { default = "cu128" }
variable "TORCH_VERSION" { default = "2.7.1" }
variable "CUDA_RUNTIME_IMAGE" {
  default = "nvidia/cuda:12.8.1-cudnn-runtime-ubuntu24.04@sha256:ac55d124da4882b497f732d8dfd9a702d5447a5f29d08d56da6f64f0a1eb34bc"
}
variable "CUDA_DEVEL_IMAGE" {
  default = "nvidia/cuda:12.8.1-cudnn-devel-ubuntu24.04@sha256:24c8e3581ea6330038b0d374920721983312627f8adbfcf390bdb4b399d280ed"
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
target "runtime" {
  context = "."
  dockerfile = "docker/Dockerfile"
  target = "runtime"
  contexts = {
    sfm_ros2_runtime = "target:ros2-runtime"
    sfm_ros2_devel = "target:ros2-devel"
  }
  tags = [SFM_IMAGE]
}
