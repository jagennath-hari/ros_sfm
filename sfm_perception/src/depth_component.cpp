#include "sfm_perception/depth.hpp"
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/synchronizer.h>
#include <message_filters/sync_policies/approximate_time.h>
#include <yaml-cpp/yaml.h>
#include <filesystem>
#include <functional>

namespace sfm_perception {
class DepthPro final:public rclcpp::Node {
  using Image=sensor_msgs::msg::Image;
  using Policy=message_filters::sync_policies::ApproximateTime<Image,Image>;
public:
  explicit DepthPro(const rclcpp::NodeOptions&options):Node("depth_pro",options) {
    if(!options.use_intra_process_comms())throw std::runtime_error("Depth Pro 2 needs intra-process composition");
    auto bundle=declare_parameter<std::string>("bundle_path","");
    if(bundle.empty())throw std::runtime_error("Depth Pro 2 requires a prepared bundle_path");
    auto config=YAML::LoadFile((std::filesystem::path(bundle)/"manifest.yaml").string());
    pipeline_=std::make_unique<DepthPipeline>(bundle);
    publisher_=create_publisher<DepthFrame>("depth/gpu",rclcpp::QoS(2).reliable());
    info_sub_=create_subscription<sensor_msgs::msg::CameraInfo>("camera_info",rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr info){info_=std::move(info);});
    std::function<void(Image::ConstSharedPtr,Image::ConstSharedPtr)> callback=[this](Image::ConstSharedPtr rgb,Image::ConstSharedPtr sparse){
      if(!info_) {RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Waiting for calibrated CameraInfo");return;}
      try {
        auto result=pipeline_->infer(std::move(rgb),info_,std::move(sparse));
        if(result)publisher_->publish(std::move(result));
        else RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),2000,"Depth GPU pool busy; frame skipped");
      }catch(const std::exception&e){RCLCPP_FATAL(get_logger(),"Depth inference failed: %s",e.what());rclcpp::shutdown();}
    };
    if(config["use_sparse_reference"].as<bool>()) {
      rgb_.subscribe(this,"rgb/image",rmw_qos_profile_sensor_data);
      sparse_.subscribe(this,"depth/reference",rmw_qos_profile_sensor_data);
      sync_=std::make_shared<message_filters::Synchronizer<Policy>>(Policy(4),rgb_,sparse_);
      sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(.005));
      sync_->registerCallback(std::bind(callback,std::placeholders::_1,std::placeholders::_2));
    }else raw_=create_subscription<Image>("rgb/image",rclcpp::SensorDataQoS().keep_last(2),
      [callback](Image::ConstSharedPtr rgb){callback(std::move(rgb),{});});
    stop_=create_service<std_srvs::srv::Trigger>("depth/stop",[this](
        const std::shared_ptr<std_srvs::srv::Trigger::Request>,std::shared_ptr<std_srvs::srv::Trigger::Response> response){
      raw_.reset();rgb_.unsubscribe();sparse_.unsubscribe();sync_.reset();
      response->success=true;response->message="Depth inference stopped";
    });
    RCLCPP_INFO(get_logger(),"%s FP16 ready: causal history %d, native %dx%d, calibrated fx",
      config["model"].as<std::string>().c_str(),config["window"].as<int>(),config["width"].as<int>(),config["height"].as<int>());
  }
private:
  std::unique_ptr<DepthPipeline>pipeline_;
  rclcpp::Publisher<DepthFrame>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr info_;
  message_filters::Subscriber<Image>rgb_,sparse_;
  std::shared_ptr<message_filters::Synchronizer<Policy>>sync_;
  rclcpp::Subscription<Image>::SharedPtr raw_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr stop_;
};
}
RCLCPP_COMPONENTS_REGISTER_NODE(sfm_perception::DepthPro)
