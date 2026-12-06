#pragma once
#include <cuda_runtime_api.h>
#include <rclcpp/type_adapter.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <opencv2/core.hpp>
#include <memory>
#include <string>

namespace sfm_perception {
struct DepthStorage {
  DepthStorage(int width,int height);
  ~DepthStorage();
  DepthStorage(const DepthStorage&)=delete;
  DepthStorage& operator=(const DepthStorage&)=delete;
  int width,height;
  uint8_t *bgr{},*source{};
  float *depth{},*weight{},*prediction{};
  cudaEvent_t ready{};
};
struct DepthFrame {
  sensor_msgs::msg::Image::ConstSharedPtr rgb;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info;
  std::shared_ptr<DepthStorage> gpu;
};
struct HostDepth {cv::Mat depth,weight,source,prediction;};
HostDepth downloadDepth(const DepthFrame&);
class DepthPipeline {
public:
  explicit DepthPipeline(const std::string&bundle);
  ~DepthPipeline();
  std::unique_ptr<DepthFrame> infer(sensor_msgs::msg::Image::ConstSharedPtr rgb,
    sensor_msgs::msg::CameraInfo::ConstSharedPtr info,
    sensor_msgs::msg::Image::ConstSharedPtr sparse={});
private:
  struct Impl;std::unique_ptr<Impl> impl_;
};
void prepareDepthRgb(const uint8_t*,int,int,float*,cudaStream_t);
void sparseMillimetres(const uint16_t*,float*,int,cudaStream_t);
void finishMetricDepth(const float*,const float*,int,int,float,float,float,float,float*,float*,uint8_t*,float*,cudaStream_t);
}
namespace rclcpp {
template<>struct TypeAdapter<sfm_perception::DepthFrame,sensor_msgs::msg::Image> {
  using is_specialized=std::true_type;
  using custom_type=sfm_perception::DepthFrame;
  using ros_message_type=sensor_msgs::msg::Image;
  static void convert_to_ros_message(const custom_type&,ros_message_type&);
  static void convert_to_custom(const ros_message_type&,custom_type&);
};
}
RCLCPP_USING_CUSTOM_TYPE_AS_ROS_MESSAGE_TYPE(sfm_perception::DepthFrame,sensor_msgs::msg::Image);
