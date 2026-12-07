#pragma once
#include <memory>
#include <string>
#include <opencv2/core.hpp>

namespace sfm {
class Segmentation {
public:
  Segmentation(const std::string &path, const std::string &device);
  ~Segmentation();
  cv::Mat predict(const cv::Mat &bgr);
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace sfm
