#include "sfm_perception/frame.hpp"
#include "sfm_perception/depth.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_srvs/srv/trigger.hpp>

namespace sfm_perception {
class SamClip final:public rclcpp::Node {
public:
  explicit SamClip(const rclcpp::NodeOptions &options):Node("sam_clip",options) {
    if(!options.use_intra_process_comms()) throw std::runtime_error("SamClip requires use_intra_process_comms=true");
    const auto bundle=declare_parameter<std::string>("bundle_path","");
    if(bundle.empty()) throw std::invalid_argument("bundle_path must point to an sfm-prepare-models FP16 engine bundle");
    pipeline_=std::make_unique<Pipeline>(bundle);
    publisher_=create_publisher<Frame>("semantics/gpu",rclcpp::QoS(2).reliable());
    auto infer=[this](sensor_msgs::msg::Image::ConstSharedPtr rgb,std::shared_ptr<const DepthFrame> depth) {
        try {
          auto frame=pipeline_->infer(std::move(rgb),std::move(depth));
          if(frame) publisher_->publish(std::move(frame));
          else RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Semantic GPU buffer pool is busy; frame skipped");
        } catch(const std::exception &e) {
          RCLCPP_FATAL(get_logger(),"Semantic inference failed: %s",e.what());
          // Fail visibly instead of exporting an apparently successful unlabeled map.
          rclcpp::shutdown();
        }
    };
    if(declare_parameter<bool>("use_gpu_depth",false)) {
      depth_subscription_=create_subscription<DepthFrame>("depth/gpu",rclcpp::QoS(2).reliable(),
        [infer](std::shared_ptr<const DepthFrame> depth){infer(depth->rgb,depth);});
    }else subscription_=create_subscription<sensor_msgs::msg::Image>("rgb/image",rclcpp::SensorDataQoS().keep_last(2),
      [infer](sensor_msgs::msg::Image::ConstSharedPtr rgb){infer(std::move(rgb),{});});
    stop_service_=create_service<std_srvs::srv::Trigger>("semantics/stop",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        // Same mutually-exclusive group as inference: any current GPU frame
        // has completed before this runs. Stop accepting queued source images.
        subscription_.reset(); depth_subscription_.reset(); response->success=true; response->message="Semantic inference stopped";
      });
    RCLCPP_INFO(get_logger(),"SAM3-LiteText + OpenCLIP FP16 ready; shared CUDA pool, ROS intra-process transport");
  }
private:
  std::unique_ptr<Pipeline> pipeline_;
  rclcpp::Publisher<Frame>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Subscription<DepthFrame>::SharedPtr depth_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_service_;
};
}
RCLCPP_COMPONENTS_REGISTER_NODE(sfm_perception::SamClip)
