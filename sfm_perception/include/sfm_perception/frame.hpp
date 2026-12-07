#pragma once
#include <cuda_runtime_api.h>
#include <memory>
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include <rclcpp/type_adapter.hpp>
#include <sensor_msgs/msg/image.hpp>
#include "sfm_perception/msg/semantic_frame.hpp"

namespace sfm_perception {
struct DepthFrame;
void check(cudaError_t status, const char *operation);

// A pool slot remains owned until every consumer releases its frame. The event
// fences all writes; consumers must wait before reading or recycling buffers.
struct Storage {
  Storage(int width, int height, int regions, int dimension);
  ~Storage();
  Storage(const Storage &) = delete;
  Storage &operator=(const Storage &) = delete;
  int width, height, capacity, count, dimension;
  std::string embedding_model;
  uint16_t *regions{};
  float *embeddings{}, *confidence{};
  cudaEvent_t ready{};
};
struct Frame {
  sensor_msgs::msg::Image::ConstSharedPtr rgb;
  std::shared_ptr<Storage> gpu;
  std::shared_ptr<const DepthFrame> depth;
};
struct HostFrame {
  cv::Mat regions;
  std::vector<float> embeddings, confidence;
};
HostFrame download(const Frame &frame,bool include_regions=true);
class Pipeline {
public:
  explicit Pipeline(const std::string &bundle);
  ~Pipeline();
  Pipeline(const Pipeline &) = delete;
  Pipeline &operator=(const Pipeline &) = delete;
  std::unique_ptr<Frame> infer(sensor_msgs::msg::Image::ConstSharedPtr rgb, std::shared_ptr<const DepthFrame> depth = {});
private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace sfm_perception

namespace rclcpp {
template<> struct TypeAdapter<sfm_perception::Frame, sfm_perception::msg::SemanticFrame> {
  using is_specialized = std::true_type;
  using custom_type = sfm_perception::Frame;
  using ros_message_type = sfm_perception::msg::SemanticFrame;
  static void convert_to_ros_message(const custom_type &source, ros_message_type &destination);
  static void convert_to_custom(const ros_message_type &, custom_type &);
};
}
RCLCPP_USING_CUSTOM_TYPE_AS_ROS_MESSAGE_TYPE(sfm_perception::Frame, sfm_perception::msg::SemanticFrame);
