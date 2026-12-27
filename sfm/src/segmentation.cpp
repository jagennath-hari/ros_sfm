#include "sfm/segmentation.hpp"
#include <stdexcept>
#include <opencv2/imgproc.hpp>
#ifdef SFM_WITH_TORCH
#include <torch/script.h>
#include <torch/cuda.h>
#include <c10/core/InferenceMode.h>
#endif

namespace sfm {
struct Segmentation::Impl {
#ifdef SFM_WITH_TORCH
  torch::jit::script::Module model;
  torch::Device device{torch::kCPU};
#endif
};
Segmentation::Segmentation(const std::string &path, const std::string &device)
  : impl_(std::make_unique<Impl>()) {
#ifdef SFM_WITH_TORCH
  if (device != "cpu" && device != "cuda") {
    throw std::invalid_argument("device must be cpu or cuda");
  }
  if (device == "cuda" && !torch::cuda::is_available()) {
    throw std::runtime_error("CUDA requested but unavailable; use device:=cpu");
  }
  impl_->device = torch::Device(device);
  impl_->model = torch::jit::load(path, impl_->device);
  impl_->model.eval();
#else
  (void)path;
  (void)device;
  throw std::runtime_error("Rebuild with SFM_WITH_TORCH=ON to load a model");
#endif
}
Segmentation::~Segmentation() = default;
cv::Mat Segmentation::predict(const cv::Mat &bgr) {
#ifdef SFM_WITH_TORCH
  c10::InferenceMode guard;
  cv::Mat rgb;
  cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
  auto x = torch::from_blob(rgb.data, {rgb.rows, rgb.cols, 3}, torch::kUInt8)
    .to(impl_->device, torch::kFloat32).permute({2, 0, 1}).unsqueeze(0) / 255.0;
  auto options = x.options();
  auto mean = torch::tensor({0.485, 0.456, 0.406}, options).view({1, 3, 1, 1});
  auto std = torch::tensor({0.229, 0.224, 0.225}, options).view({1, 3, 1, 1});
  auto result = impl_->model.forward({(x - mean) / std});
  if (!result.isTensor()) {
    throw std::runtime_error("Model must return a [1,C,H,W] logits tensor");
  }
  auto logits = result.toTensor();
  if (logits.dim() != 4 || logits.size(0) != 1 || logits.size(1) < 1 ||
      logits.size(1) > 256 || logits.size(2) < 1 || logits.size(3) < 1) {
    throw std::runtime_error("Expected [1,C,H,W] logits, 1 <= C <= 256");
  }
  auto labels = logits.argmax(1).squeeze(0).to(torch::kCPU, torch::kUInt8).contiguous();
  cv::Mat small(labels.size(0), labels.size(1), CV_8UC1, labels.data_ptr());
  cv::Mat output;
  cv::resize(small, output, bgr.size(), 0, 0, cv::INTER_NEAREST);
  return output;
#else
  (void)bgr;
  throw std::runtime_error("Torch support is disabled");
#endif
}
}  // namespace sfm
