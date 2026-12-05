#include "sfm/semantic_sfm.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <opencv2/imgproc.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <rclcpp_components/register_node_macro.hpp>

namespace sfm {
SemanticSfm::SemanticSfm(const rclcpp::NodeOptions &options)
    : Node("structure_from_motion", options),
      buffer_(get_clock()), listener_(buffer_, this, false) {
    const auto rgb = declare_parameter<std::string>("rgb_topic", "rgb/image");
    const auto depth = declare_parameter<std::string>("depth_topic", "depth/image");
    const auto info = declare_parameter<std::string>("camera_topic", "camera_info");
    const auto odom = declare_parameter<std::string>("odom_topic", "odometry");
    const auto model = declare_parameter<std::string>("model_path", "");
    const auto device = declare_parameter<std::string>("device", "cpu");
    gpu_semantics_ = declare_parameter<bool>("use_gpu_semantics", false);
    gpu_depth_=declare_parameter<bool>("use_gpu_depth",false);
    const auto depth_bundle=declare_parameter<std::string>("depth_bundle","");
    if(gpu_depth_ && (device!="cuda" || depth_bundle.empty()))throw std::invalid_argument("GPU depth requires CUDA and depth_bundle");
    const auto bundle = declare_parameter<std::string>("semantic_bundle", "");
    const double leaf = declare_parameter<double>("leaf_size", 0.1);
    const int capacity = declare_parameter<int>("max_voxels", 1000000);
    stride_ = declare_parameter<int>("pixel_stride", 4);
    min_depth_ = declare_parameter<double>("min_depth", 0.1);
    max_depth_ = declare_parameter<double>("max_depth", 30.0);
    const int queue = declare_parameter<int>("sync_queue_size", 30);
    const double slop = declare_parameter<double>("sync_slop", 0.05);
    max_frames_ = declare_parameter<int>("max_frames", 100000);
    output_dir_ = declare_parameter<std::string>("output_dir", "");
    if (capacity < 1 || stride_ < 1 || queue < 1 || max_frames_ < 1 ||
        !std::isfinite(slop) || slop <= 0 || !std::isfinite(min_depth_) ||
        !std::isfinite(max_depth_) || min_depth_ < 0 || max_depth_ <= min_depth_) {
      throw std::invalid_argument("Invalid map, depth, frame or synchronization parameters");
    }
    const int feature_capacity=declare_parameter<int>("max_feature_regions",100000);
    const double cosine=declare_parameter<double>("association_cosine",.8);
    const double overlap=declare_parameter<double>("association_overlap",.25);
    const double cloud_rate=declare_parameter<double>("cloud_publish_rate",2.0);
    if(feature_capacity<1 || !std::isfinite(cloud_rate) || cloud_rate<=0 || cloud_rate>30)
      throw std::invalid_argument("Invalid feature capacity or cloud rate");
    map_ = std::make_unique<sfm::VoxelMap>(leaf, capacity,feature_capacity,cosine,overlap);
    declare_parameter<std::vector<double>>("query_embedding",std::vector<double>{});
    declare_parameter<std::string>("query_text","");
    parameter_callback_=add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>&params) {
      rcl_interfaces::msg::SetParametersResult result;result.successful=true;
      try {
        const rclcpp::Parameter *embedding=nullptr;
        for(const auto &p:params) {
          if(p.get_name()=="query_embedding") {p.as_double_array();embedding=&p;}
          if(p.get_name()=="query_text")p.as_string();
        }
        if(embedding)map_->setQuery(embedding->as_double_array());
        if(embedding || std::any_of(params.begin(),params.end(),[](const auto&p){return p.get_name()=="query_text";}))last_saved_frames_=-1;
      }catch(const std::exception&e){result.successful=false;result.reason=e.what();}
      return result;
    });
    cloud_timer_=create_wall_timer(std::chrono::duration<double>(1.0/cloud_rate),[this]{publishCloud();});
    if (gpu_semantics_ && (!model.empty() || device != "cuda" || bundle.empty()))
      throw std::invalid_argument("GPU semantics needs device=cuda and semantic_bundle, without model_path");
    if (!model.empty()) segmenter_ = std::make_unique<sfm::Segmentation>(model, device);
    else if (!gpu_semantics_) RCLCPP_WARN(get_logger(), "No model_path: RGB geometry baseline; every label is 0 (unclassified)");
    if (!output_dir_.empty()) {
      // Refuse to overwrite an earlier run.
      if (!std::filesystem::create_directories(output_dir_)) {
        throw std::runtime_error("output_dir already exists; choose a fresh run directory");
      }
      if (gpu_semantics_) std::filesystem::copy_file(
        std::filesystem::path(bundle)/"manifest.yaml", std::filesystem::path(output_dir_)/"semantic_model.yaml");
    }
    if(gpu_depth_ && !output_dir_.empty())std::filesystem::copy_file(
      std::filesystem::path(depth_bundle)/"manifest.yaml",std::filesystem::path(output_dir_)/"depth_model.yaml");
    const auto output_qos = rclcpp::QoS(1).reliable().transient_local();
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("sfm/cloud", output_qos);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("sfm/trajectory", output_qos);
    graph_pub_ = create_publisher<sfm::msg::MapGraph>("sfm/MapGraph", output_qos);
    labels_pub_ = create_publisher<Image>("sfm/labels", rclcpp::SensorDataQoS().keep_last(1));
    overlay_pub_ = create_publisher<Image>("sfm/overlay", rclcpp::SensorDataQoS().keep_last(1));
    progress_pub_ = create_publisher<std_msgs::msg::Header>("sfm/progress", rclcpp::QoS(10).reliable());
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(info, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::CameraInfo::ConstSharedPtr msg) { info_ = msg; });
    if(!gpu_depth_)depth_sub_.subscribe(this, depth, rmw_qos_profile_sensor_data);
    odom_sub_.subscribe(this, odom, rmw_qos_profile_sensor_data);
    if (gpu_semantics_) {
#ifdef SFM_WITH_TENSORRT
      if (!options.use_intra_process_comms()) throw std::runtime_error("GPU semantics needs intra-process composition");
      semantic_sub_ = create_subscription<sfm_perception::Frame>("semantics/gpu", rclcpp::QoS(2).reliable(),
        [this](std::shared_ptr<const sfm_perception::Frame> frame) {
          const auto stamp = rclcpp::Time(frame->rgb->header.stamp).nanoseconds();
          semantic_frames_[stamp] = frame;
          while (semantic_frames_.size() > 2) semantic_frames_.erase(semantic_frames_.begin());
          if(gpu_depth_) {
            if(!frame->depth)throw std::runtime_error("GPU semantic frame is missing depth");
            depth_frames_[stamp]=frame->depth;
            while(depth_frames_.size()>2)depth_frames_.erase(depth_frames_.begin());
            auto header_only=std::make_shared<Image>();header_only->header=frame->rgb->header;
            header_only->width=frame->rgb->width;header_only->height=frame->rgb->height;header_only->encoding="32FC1";
            ready_depth_.add(header_only);
          }
          ready_images_.add(frame->rgb);
        });
#else
      throw std::runtime_error("Rebuild with SFM_WITH_TENSORRT=ON for SAM 3 / CLIP semantics");
#endif
    } else {
      if(!gpu_depth_)rgb_sub_.subscribe(this,rgb,rmw_qos_profile_sensor_data);
    }
#ifdef SFM_WITH_TENSORRT
    if(gpu_depth_ && !gpu_semantics_) {
      if(!options.use_intra_process_comms())throw std::runtime_error("GPU depth needs intra-process composition");
      depth_gpu_sub_=create_subscription<sfm_perception::DepthFrame>("depth/gpu",rclcpp::QoS(2).reliable(),
        [this](std::shared_ptr<const sfm_perception::DepthFrame> frame) {
          const auto stamp=rclcpp::Time(frame->rgb->header.stamp).nanoseconds();depth_frames_[stamp]=frame;
          while(depth_frames_.size()>2)depth_frames_.erase(depth_frames_.begin());
          auto header_only=std::make_shared<Image>();header_only->header=frame->rgb->header;
          header_only->width=frame->rgb->width;header_only->height=frame->rgb->height;header_only->encoding="32FC1";
          ready_depth_.add(header_only);ready_images_.add(frame->rgb);
        });
    }
    if(gpu_depth_)sync_=std::make_shared<message_filters::Synchronizer<Policy>>(Policy(queue),ready_images_,ready_depth_,odom_sub_);
    else if(gpu_semantics_)sync_=std::make_shared<message_filters::Synchronizer<Policy>>(Policy(queue),ready_images_,depth_sub_,odom_sub_);
    else sync_=std::make_shared<message_filters::Synchronizer<Policy>>(Policy(queue),rgb_sub_,depth_sub_,odom_sub_);
#else
    if(gpu_depth_)throw std::runtime_error("Rebuild with SFM_WITH_TENSORRT for Depth Pro 2");
    sync_=std::make_shared<message_filters::Synchronizer<Policy>>(Policy(queue),rgb_sub_,depth_sub_,odom_sub_);
#endif
    sync_->setMaxIntervalDuration(rclcpp::Duration::from_seconds(slop));
    sync_->registerCallback(std::bind(&SemanticSfm::process, this,
      std::placeholders::_1, std::placeholders::_2, std::placeholders::_3));
    save_service_ = create_service<std_srvs::srv::Trigger>("sfm/save_map",
      [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
             std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
        response->success = save();
        response->message = response->success ? "Map exported" : "Map export failed";
      });
    RCLCPP_INFO(get_logger(), "Waiting for RGB, registered depth, CameraInfo, odometry and calibrated TF");
  }

SemanticSfm::~SemanticSfm() { save(); }

bool SemanticSfm::save() {
    if (output_dir_.empty() || last_saved_frames_ == processed_) return true;
    try {
      if (processed_ == 0) throw std::runtime_error("No valid frames processed; no map to export");
      publishCloud();
      const auto saved_cloud = map_->cloud();
      const auto featured=std::count_if(saved_cloud.begin(),saved_cloud.end(),[](const auto&p){return p.feature_id!=0;});
      const auto labeled = std::count_if(saved_cloud.begin(), saved_cloud.end(), [](const auto &point) { return point.label != 0; });
      if (pcl::io::savePCDFileBinary(output_dir_ + "/map.pcd", saved_cloud) != 0) {
        throw std::runtime_error("PCD export failed");
      }
      std::ofstream trajectory(output_dir_ + "/trajectory.tum");
      trajectory << std::fixed << std::setprecision(9);
      for (const auto &p : path_.poses) {
        const auto &t = p.pose.position;
        const auto &q = p.pose.orientation;
        trajectory << rclcpp::Time(p.header.stamp).seconds() << ' '
          << t.x << ' ' << t.y << ' ' << t.z << ' '
          << q.x << ' ' << q.y << ' ' << q.z << ' ' << q.w << '\n';
      }
      trajectory.close();
      if (!trajectory) throw std::runtime_error("Trajectory export failed");
      if (gpu_semantics_) {
        auto features=map_->featureTable();feature_rows_=map_->featureCount();
        std::ofstream archive(output_dir_+"/region_features.f32",std::ios::binary|std::ios::trunc);
        archive.write(reinterpret_cast<const char *>(features.data()),features.size()*sizeof(float));archive.close();
        if(!archive)throw std::runtime_error("Fused feature table export failed");
        std::ofstream metadata(output_dir_+"/features.yaml");
        metadata << "schema_version: 3\nembedding_dim: 512\nfeature_rows: " << feature_rows_
          << "\nfeature_index_field: feature_id\nindex_base: 1\nunknown_id: 0\n"
          << "storage: little-endian float32 row-major unit-normalized\n"
          << "semantic_confidence: bounded weighted temporal agreement\n"
          << "region_policy: geometry-and-feature-associated groups; not guaranteed object instances\n"
          << "query_embedding: [";
        const auto query=get_parameter("query_embedding").as_double_array();
        for(size_t i=0;i<query.size();++i){if(i)metadata<<", ";metadata<<std::setprecision(17)<<query[i];}
        metadata << "]\n";metadata.close();
        if(!metadata)throw std::runtime_error("Feature metadata export failed");
      }
      std::ofstream report(output_dir_ + "/run.json");
      report << "{\n  \"processed_frames\": " << processed_
        << ",\n  \"rejected_frames\": " << rejected_
        << ",\n  \"map_points\": " << saved_cloud.size()
        << ",\n  \"labeled_points\": " << labeled
        << ",\n  \"feature_mapped_points\": " << featured
        << ",\n  \"voxel_capacity_reached\": " << (map_->saturated() ? "true" : "false")
        << ",\n  \"intra_process_enabled\": " << (get_node_options().use_intra_process_comms() ? "true" : "false")
        << ",\n  \"segmentation_enabled\": " << ((segmenter_ || gpu_semantics_) ? "true" : "false")
        << ",\n  \"gpu_semantics_enabled\": " << (gpu_semantics_ ? "true" : "false")
        << ",\n  \"gpu_depth_enabled\": " << (gpu_depth_?"true":"false")
        << ",\n  \"feature_rows\": " << feature_rows_
        << ",\n  \"embedding_dim\": " << (gpu_semantics_ ? 512 : 0) << "\n}\n";
      report.close();
      if (!report) throw std::runtime_error("Report export failed");
      last_saved_frames_ = processed_;
      RCLCPP_INFO(get_logger(), "Saved map, camera trajectory and run counts to %s", output_dir_.c_str());
      return true;
    } catch (const std::exception &e) {
      RCLCPP_ERROR(get_logger(), "Export failed: %s", e.what());
      return false;
    }
  }

void SemanticSfm::publishCloud() {
  if(cloud_header_.frame_id.empty() || !cloud_pub_ || !rclcpp::ok(get_node_base_interface()->get_context()))return;
  auto cloud=std::make_unique<sensor_msgs::msg::PointCloud2>();
  pcl::toROSMsg(map_->cloud(),*cloud);cloud->header=cloud_header_;cloud_pub_->publish(std::move(cloud));
}

void SemanticSfm::process(const Image::ConstSharedPtr &rgb, const Image::ConstSharedPtr &depth,
               const Odom::ConstSharedPtr &odom) {
    try {
      if (processed_ >= max_frames_) throw std::runtime_error("max_frames reached; stop playback and export");
      if (!info_) throw std::runtime_error("Waiting for CameraInfo");
      if (rgb->header.frame_id.empty() || odom->child_frame_id.empty() || odom->header.frame_id.empty()) {
        throw std::runtime_error("RGB and odometry must name their coordinate frames");
      }
      if (depth->header.frame_id != rgb->header.frame_id || info_->header.frame_id != rgb->header.frame_id ||
          info_->width != rgb->width || info_->height != rgb->height) {
        throw std::runtime_error("Depth and CameraInfo must be registered to the RGB optical frame and dimensions");
      }
      if (!path_.header.frame_id.empty() && path_.header.frame_id != odom->header.frame_id) {
        throw std::runtime_error("Odometry world frame changed during a run");
      }
      if (!path_.poses.empty() && rclcpp::Time(rgb->header.stamp) <= rclcpp::Time(path_.poses.back().header.stamp)) {
        throw std::runtime_error("Non-increasing RGB timestamp; restart mapper for bag replay");
      }
      if (depth->encoding != "32FC1" && depth->encoding != "16UC1") {
        throw std::runtime_error("Depth encoding must be 32FC1 or 16UC1");
      }
      const auto &o = odom->pose.pose;
      Eigen::Quaterniond q(o.orientation.w, o.orientation.x, o.orientation.y, o.orientation.z);
      Eigen::Vector3d t(o.position.x, o.position.y, o.position.z);
      if (!q.coeffs().allFinite() || q.norm() < 1e-8 || !t.allFinite()) {
        throw std::runtime_error("Invalid odometry pose");
      }
      Eigen::Isometry3d world_from_body = Eigen::Isometry3d::Identity();
      world_from_body.linear() = q.normalized().toRotationMatrix();
      world_from_body.translation() = t;
      Eigen::Isometry3d body_from_camera = Eigen::Isometry3d::Identity();
      if (odom->child_frame_id != rgb->header.frame_id) {
        body_from_camera = tf2::transformToEigen(buffer_.lookupTransform(
          odom->child_frame_id, rgb->header.frame_id, rclcpp::Time(rgb->header.stamp)));
      }
      const Eigen::Isometry3d pose = world_from_body * body_from_camera;
      auto color = cv_bridge::toCvShare(rgb, "bgr8");
      cv_bridge::CvImageConstPtr depth_cv;
      cv::Mat depth_weight,depth_source;
#ifdef SFM_WITH_TENSORRT
      if(gpu_depth_) {
        auto stamp=rclcpp::Time(rgb->header.stamp).nanoseconds();auto found=depth_frames_.find(stamp);
        if(found==depth_frames_.end())throw std::runtime_error("GPU depth frame expired before pose synchronization");
        auto dense=sfm_perception::downloadDepth(*found->second);depth_frames_.erase(found);
        depth_cv=std::make_shared<cv_bridge::CvImage>(rgb->header,"32FC1",dense.depth);
        depth_weight=std::move(dense.weight);depth_source=std::move(dense.source);
      }else
#endif
      depth_cv=cv_bridge::toCvShare(depth);
      cv::Mat labels = segmenter_ ? segmenter_->predict(color->image) :
        cv::Mat::zeros(color->image.size(), CV_8UC1);
      cv::Mat regions;
      std::vector<float> embeddings,confidence;
#ifdef SFM_WITH_TENSORRT
      if (gpu_semantics_) {
        const auto stamp = rclcpp::Time(rgb->header.stamp).nanoseconds();
        auto found = semantic_frames_.find(stamp);
        if (found == semantic_frames_.end()) throw std::runtime_error("Semantic frame expired before depth/pose synchronization");
        auto semantic = sfm_perception::download(*found->second);
        semantic_frames_.erase(found);
        regions = std::move(semantic.regions);
        embeddings = std::move(semantic.embeddings); confidence = std::move(semantic.confidence);
      }
#endif
      // Rectified pinhole images are required. P includes rectified focal lengths/principal point.
      const auto &p = info_->p;
      std::vector<uint16_t> observed_regions;
      auto local = sfm::project(color->image, depth_cv->image, labels,
        p[0], p[5], p[2], p[6], stride_, min_depth_, max_depth_, pose,
        regions, gpu_semantics_ ? &observed_regions : nullptr, depth_weight,depth_source);
      if (local.empty()) throw std::runtime_error("No valid depth samples in frame");
      if (gpu_semantics_) {
        std::vector<uint64_t> local_regions(observed_regions.begin(),observed_regions.end());
        map_->integrate(local,local_regions,embeddings,confidence);
        feature_rows_=map_->featureCount();
        if(map_->featureSaturated())RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),10000,"Feature bank capacity reached; new groups remain unknown");
      } else map_->insert(local);
      if (labels_pub_->get_subscription_count())
        labels_pub_->publish(*cv_bridge::CvImage(rgb->header, gpu_semantics_?"16UC1":"mono8", gpu_semantics_?regions:labels).toImageMsg());
      if (overlay_pub_->get_subscription_count()) {
        cv::Mat overlay = color->image.clone();
        for (int v=0;v<labels.rows;++v) for (int u=0;u<labels.cols;++u) {
          const auto label=regions.empty()?uint16_t(labels.at<uint8_t>(v,u)):regions.at<uint16_t>(v,u);
          if (label) overlay.at<cv::Vec3b>(v,u) = .5*overlay.at<cv::Vec3b>(v,u) +
            .5*cv::Vec3b((label*67)%192+63,(label*131)%192+63,(label*43)%192+63);
        }
        if(gpu_semantics_)cv::putText(overlay,"Automatic regions (frame-local colors)",cv::Point(8,20),
          cv::FONT_HERSHEY_SIMPLEX,.5,cv::Scalar(255,255,255),1,cv::LINE_AA);
        overlay_pub_->publish(*cv_bridge::CvImage(rgb->header, "bgr8", overlay).toImageMsg());
      }
      cloud_header_=rgb->header;cloud_header_.frame_id=odom->header.frame_id;
      geometry_msgs::msg::PoseStamped camera_pose;
      camera_pose.header = cloud_header_;
      camera_pose.pose.position.x = pose.translation().x();
      camera_pose.pose.position.y = pose.translation().y();
      camera_pose.pose.position.z = pose.translation().z();
      Eigen::Quaterniond cq(pose.linear());
      camera_pose.pose.orientation.x = cq.x(); camera_pose.pose.orientation.y = cq.y();
      camera_pose.pose.orientation.z = cq.z(); camera_pose.pose.orientation.w = cq.w();
      path_.header = camera_pose.header;
      path_.poses.push_back(camera_pose);
      path_pub_->publish(path_);
      graph_.header = camera_pose.header;
      graph_.map_to_odom.rotation.w = 1.0;
      graph_.poses_id.push_back(static_cast<int32_t>(processed_));
      graph_.poses.push_back(camera_pose.pose);
      graph_pub_->publish(graph_);
      ++processed_;
      progress_pub_->publish(rgb->header);
      if (map_->saturated()) RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "Voxel capacity reached; new spatial cells are being omitted");
    } catch (const std::exception &e) {
      ++rejected_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Frame rejected: %s", e.what());
    }
  }
}  // namespace sfm

RCLCPP_COMPONENTS_REGISTER_NODE(sfm::SemanticSfm)
