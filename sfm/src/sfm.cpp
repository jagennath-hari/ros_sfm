#include "sfm/semantic_sfm.hpp"
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <opencv2/imgproc.hpp>
#include <cv_bridge/cv_bridge.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/io/pcd_io.h>
#include <rclcpp_components/register_node_macro.hpp>
#include <yaml-cpp/yaml.h>

namespace sfm {
namespace {
std::string jsonString(const std::string &value) {
  std::ostringstream out;out<<'"';
  for(unsigned char c:value) {
    if(c=='"' || c=='\\')out<<'\\'<<c;
    else if(c<32)out<<"\\u"<<std::hex<<std::setw(4)<<std::setfill('0')<<int(c)<<std::dec;
    else out<<c;
  }
  out<<'"';return out.str();
}
Eigen::Isometry3d messagePose(const geometry_msgs::msg::Pose&p) {
  Eigen::Quaterniond q(p.orientation.w,p.orientation.x,p.orientation.y,p.orientation.z);Eigen::Vector3d t(p.position.x,p.position.y,p.position.z);
  if(!q.coeffs().allFinite() || q.norm()<1e-8 || !t.allFinite())throw std::invalid_argument("Invalid pose quaternion/translation");
  Eigen::Isometry3d out=Eigen::Isometry3d::Identity();out.linear()=q.normalized().toRotationMatrix();out.translation()=t;return out;
}
}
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
    if(gpu_semantics_) {
      const auto manifest=YAML::LoadFile((std::filesystem::path(bundle)/"manifest.yaml").string());
      if(manifest["schema_version"].as<int>()!=4)throw std::invalid_argument("Expected SigLIP 2 bundle schema 4; prepare models again");
      embedding_dimension_=manifest["embedding_dim"].as<size_t>();embedding_model_=manifest["embedding_model"].as<std::string>();
    }
    rcl_interfaces::msg::ParameterDescriptor encoder_descriptor;encoder_descriptor.read_only=true;
    if(declare_parameter<int>("embedding_dim",int(embedding_dimension_),encoder_descriptor)!=int(embedding_dimension_) ||
       declare_parameter<std::string>("embedding_model",embedding_model_,encoder_descriptor)!=embedding_model_)
      throw std::invalid_argument("Encoder parameters must match the prepared bundle");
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
    fusion_config_.confirmation_views=declare_parameter<int>("prediction_confirmation_views",3);
    fusion_config_.semantic_views=declare_parameter<int>("semantic_confirmation_views",2);
    const int candidate_capacity=declare_parameter<int>("max_candidate_voxels",200000);
    const int edge_capacity=declare_parameter<int>("max_scene_edges",200000);
    if(candidate_capacity<1 || edge_capacity<1)throw std::invalid_argument("Candidate and scene-edge capacities must be positive");
    fusion_config_.max_candidates=candidate_capacity;fusion_config_.max_edges=edge_capacity;
    fusion_config_.candidate_ttl=declare_parameter<int>("candidate_ttl_frames",30);
    fusion_config_.maintenance_interval=declare_parameter<int>("fusion_maintenance_interval",10);
    fusion_config_.view_baseline=declare_parameter<double>("confirmation_baseline",.10);
    fusion_config_.absolute_tolerance=declare_parameter<double>("depth_consistency_absolute",.08);
    fusion_config_.relative_tolerance=declare_parameter<double>("depth_consistency_relative",.03);
    fusion_config_.normal_cosine=declare_parameter<double>("surface_normal_cosine",.8);
    fusion_config_.object_confirmation_views=declare_parameter<int>("object_confirmation_views",3);
    fusion_config_.object_cosine=declare_parameter<double>("object_association_cosine",.88);
    fusion_config_.object_max_extent=declare_parameter<double>("object_max_extent",3.);
    fusion_config_.contradiction_limit=declare_parameter<double>("surface_contradiction_limit",3.);
    fusion_config_.minimum_agreement=declare_parameter<double>("minimum_semantic_agreement",.6);
    const double cloud_rate=declare_parameter<double>("cloud_publish_rate",2.0);
    if(feature_capacity<1 || !std::isfinite(cloud_rate) || cloud_rate<=0 || cloud_rate>30)
      throw std::invalid_argument("Invalid feature capacity or cloud rate");
    map_ = std::make_unique<sfm::VoxelMap>(leaf, capacity,feature_capacity,cosine,overlap,fusion_config_,embedding_dimension_);
    cuda_geometry_=declare_parameter<bool>("use_cuda_geometry",gpu_depth_ || gpu_semantics_,encoder_descriptor);
    depth_consistency_=std::make_unique<sfm::ObservationGeometry>(fusion_config_,cuda_geometry_);
    reconstruction_config_={leaf,min_depth_,max_depth_,size_t(capacity),size_t(feature_capacity),embedding_dimension_,stride_,float(cosine),float(overlap),fusion_config_,cuda_geometry_};
    const int prefetch_frames=declare_parameter<int>("reconstruction_prefetch_frames",2,encoder_descriptor);
    const int prefetch_mib=declare_parameter<int>("reconstruction_prefetch_mib",64,encoder_descriptor);
    reconstruction_debounce_seconds_=declare_parameter<double>("reconstruction_debounce_seconds",.25,encoder_descriptor);
    if(prefetch_frames<0 || prefetch_frames>16 || prefetch_mib<1 || prefetch_mib>4096 ||
       !std::isfinite(reconstruction_debounce_seconds_) || reconstruction_debounce_seconds_<0 || reconstruction_debounce_seconds_>30)
      throw std::invalid_argument("Invalid reconstruction prefetch/debounce settings");
    reconstruction_config_.prefetch_frames=prefetch_frames;reconstruction_config_.prefetch_bytes=size_t(prefetch_mib)<<20;
    correction_enabled_=declare_parameter<bool>("enable_pose_correction",false);
    optimized_frame_=declare_parameter<std::string>("optimized_frame","map");
    const int history=declare_parameter<int>("pose_history_samples",200000);
    const double pose_gap=declare_parameter<double>("pose_history_max_gap",.25);
    const double cache_gib=declare_parameter<double>("observation_cache_gib",64.);
    auto cache_directory=declare_parameter<std::string>("observation_cache_dir","");
    if(history<2 || !std::isfinite(cache_gib) || cache_gib<=0 || cache_gib>1048576 || optimized_frame_.empty())throw std::invalid_argument("Invalid reconstruction cache/history settings");
    if(correction_enabled_)pose_tracker_=std::make_unique<sfm::PoseCorrectionTracker>(history,pose_gap);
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
        if(embedding || std::any_of(params.begin(),params.end(),[](const auto&p){return p.get_name()=="query_text";})){last_saved_frames_=-1;advanceRevision();}
      }catch(const std::exception&e){result.successful=false;result.reason=e.what();}
      return result;
    });
    fusion_timer_=create_wall_timer(std::chrono::milliseconds(1),[this]{finishObservation();});
    fusion_timer_->cancel();
    cloud_timer_=create_wall_timer(std::chrono::duration<double>(1.0/cloud_rate),[this]{pollReconstruction();publishCloud();});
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
    if(correction_enabled_) {
      if(cache_directory.empty()) {
        if(!output_dir_.empty())cache_directory=(std::filesystem::path(output_dir_)/"observations").string();
        else {
          auto base=std::filesystem::temp_directory_path()/("sfm-observations-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
          cache_directory=base.string();
        }
      }
      journal_=std::make_unique<sfm::ObservationJournal>(cache_directory,uint64_t(cache_gib*(1ull<<30)));
      optimized_sub_=create_subscription<nav_msgs::msg::Path>("poses/optimized",rclcpp::QoS(2).reliable(),
        [this](nav_msgs::msg::Path::ConstSharedPtr path){if(corrections_frozen_)return;pending_poses_=std::move(path);std::string error;if(applyPoses(*pending_poses_,error))pending_poses_.reset();else reconstruction_error_=error;});
      correction_odom_sub_=create_subscription<Odom>("poses/odometry",rclcpp::SensorDataQoS().keep_last(1000),
        [this](Odom::ConstSharedPtr odom){try {
          if(odom->header.frame_id.empty() || odom->child_frame_id.empty())throw std::invalid_argument("Correction odometry needs world/body frames");
          if((!correction_source_.empty() && correction_source_!=odom->header.frame_id) || (!correction_body_.empty() && correction_body_!=odom->child_frame_id))throw std::invalid_argument("Correction odometry frames changed");
          correction_source_=odom->header.frame_id;correction_body_=odom->child_frame_id;
          pose_tracker_->observe({rclcpp::Time(odom->header.stamp).nanoseconds(),messagePose(odom->pose.pose)});
        }catch(const std::exception&e){reconstruction_error_=e.what();RCLCPP_ERROR_THROTTLE(get_logger(),*get_clock(),2000,"Correction odometry rejected: %s",e.what());}});
      apply_poses_service_=create_service<sfm::srv::ApplyPoseGraph>("sfm/apply_pose_graph",
        [this](const std::shared_ptr<sfm::srv::ApplyPoseGraph::Request>request,std::shared_ptr<sfm::srv::ApplyPoseGraph::Response>response){
          response->success=applyPoses(request->path,response->message);response->pose_revision=pose_tracker_->field().revision;
          if(response->success){pending_poses_.reset();if(request->freeze)corrections_frozen_=true;}});
    }
    const auto output_qos = rclcpp::QoS(1).reliable().transient_local();
    cloud_pub_ = create_publisher<sensor_msgs::msg::PointCloud2>("sfm/cloud", output_qos);
    path_pub_ = create_publisher<nav_msgs::msg::Path>("sfm/trajectory", output_qos);
    graph_pub_ = create_publisher<sfm::msg::MapGraph>("sfm/MapGraph", output_qos);
    scene_pub_=create_publisher<sfm::msg::SceneGraph>("sfm/scene_graph",output_qos);
    scene_markers_pub_=create_publisher<visualization_msgs::msg::MarkerArray>("sfm/scene_graph_markers",output_qos);
    revision_pub_=create_publisher<sfm::msg::MapRevision>("sfm/revision",output_qos);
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
          if(frame->gpu->dimension!=int(embedding_dimension_) || frame->gpu->embedding_model!=embedding_model_)
            throw std::runtime_error("Semantic frame encoder differs from map encoder");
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
      throw std::runtime_error("Rebuild with SFM_WITH_TENSORRT=ON for SAM 3 / SigLIP 2 semantics");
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

SemanticSfm::~SemanticSfm() {
  save();
  if(reconstruction_.valid()) {if(replay_control_)replay_control_->cancel();reconstruction_.wait();}
}

bool SemanticSfm::applyPoses(const nav_msgs::msg::Path&path,std::string&message) {
  try {
    finishObservation();
    if(!correction_enabled_)throw std::runtime_error("Pose correction is disabled");
    if(path.header.frame_id!=optimized_frame_)throw std::invalid_argument("Optimized path frame differs from optimized_frame");
    std::vector<sfm::TimedPose> poses;poses.reserve(path.poses.size());
    for(const auto&p:path.poses) {
      if(!p.header.frame_id.empty() && p.header.frame_id!=path.header.frame_id)throw std::invalid_argument("Optimized path contains inconsistent pose frames");
      poses.push_back({rclcpp::Time(p.header.stamp).nanoseconds(),messagePose(p.pose)});
    }
    bool changed=pose_tracker_->update(poses);reconstruction_error_.clear();
    if(changed) {
      if(replay_control_)replay_control_->cancel();
      reconstruction_not_before_=std::chrono::steady_clock::now()+std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(reconstruction_debounce_seconds_));
      if(journal_->entries().empty())applied_field_=pose_tracker_->field();
      else launchReconstruction();
      RCLCPP_INFO(get_logger(),"Accepted optimized trajectory revision %lu (%zu anchors)",pose_tracker_->field().revision,poses.size());
    }
    message=changed?"Optimized poses accepted; reconstruction scheduled":"Optimized poses already known";return true;
  }catch(const std::exception&e){message=e.what();return false;}
}

void SemanticSfm::launchReconstruction(bool immediate) {
  if(!correction_enabled_ || reconstruction_.valid() || ready_reconstruction_ || journal_->entries().empty() ||
     applied_field_.revision==pose_tracker_->field().revision)return;
  if(!immediate && !corrections_frozen_ && std::chrono::steady_clock::now()<reconstruction_not_before_)return;
  auto entries=journal_->entries();auto field=pose_tracker_->field();auto config=reconstruction_config_;auto lineage=observation_regions_;
  auto logger=get_logger();
  auto control=std::make_shared<sfm::ReplayControl>(field.revision,entries.size(),[logger](const sfm::ReplayProgress&p) {
    auto remaining=p.remainingSeconds();
    const auto eta=remaining<0?std::string("pending"):std::to_string(int(std::ceil(remaining)))+"s";
    RCLCPP_INFO(logger,"Reconstruction revision %lu: %zu/%zu observations (%.1f%%), stage=%s, elapsed=%.1fs, remaining~%s",
      p.revision,p.completed,p.total,p.total?100.*p.completed/p.total:0.,p.stage.c_str(),p.elapsed_seconds,eta.c_str());
  });
  replay_control_=control;reconstruction_error_.clear();
  reconstruction_=std::async(std::launch::async,[entries=std::move(entries),field=std::move(field),config,lineage=std::move(lineage),control]()mutable {
    return sfm::rebuildObservations(entries,std::move(field),config,lineage,control);
  });
  publishRevision();
}

void SemanticSfm::recordReplayMetrics(bool cancelled) {
  if(!replay_control_)return;
  auto p=replay_control_->snapshot();
  replay_totals_.elapsed_seconds+=p.elapsed_seconds;replay_totals_.read_seconds+=p.read_seconds;
  replay_totals_.geometry_seconds+=p.geometry_seconds;replay_totals_.fusion_seconds+=p.fusion_seconds;
  replay_totals_.finalization_seconds+=p.finalization_seconds;replay_totals_.wait_seconds+=p.wait_seconds;
  replay_totals_.peak_queue_bytes=std::max(replay_totals_.peak_queue_bytes,p.peak_queue_bytes);
  replay_totals_.peak_queued=std::max(replay_totals_.peak_queued,p.peak_queued);
  if(cancelled) {
    ++cancelled_reconstructions_;
    RCLCPP_INFO(get_logger(),"Cancelled obsolete reconstruction revision %lu after %zu/%zu observations (%.1fs); latest revision is %lu",
      p.revision,p.completed,p.total,p.elapsed_seconds,pose_tracker_->field().revision);
  }
  replay_control_.reset();
}

void SemanticSfm::pollReconstruction(bool finish) {
  finishObservation();
  if(!correction_enabled_)return;
  if(pending_poses_) {
    std::string error;if(applyPoses(*pending_poses_,error))pending_poses_.reset();else {
      reconstruction_error_=error;
      if(finish)throw std::runtime_error("Pending optimized poses cannot be applied: "+error);
    }
  }
  if(!reconstruction_error_.empty() && !pending_poses_){if(finish)throw std::runtime_error(reconstruction_error_);return;}
  try {
    do {
      if(reconstruction_.valid()) {
        if(!finish && reconstruction_.wait_for(std::chrono::seconds(0))!=std::future_status::ready)return;
        try {ready_reconstruction_=reconstruction_.get();}
        catch(const sfm::ReplayCancelled&) {recordReplayMetrics(true);}
      }
      if(ready_reconstruction_) {
        if(ready_reconstruction_->field.revision!=pose_tracker_->field().revision) {
          ready_reconstruction_.reset();recordReplayMetrics(true);
        }else if(ready_reconstruction_->count<journal_->entries().size()) {
          // The journal grows while a worker rebuilds. Catch up in a worker too,
          // leaving live perception callbacks free and reusing the same map,
          // temporal depth history, cancellation token and timing counters.
          auto product=std::move(*ready_reconstruction_);ready_reconstruction_.reset();
          auto entries=journal_->entries();auto lineage=observation_regions_;auto config=reconstruction_config_;auto control=replay_control_;
          reconstruction_=std::async(std::launch::async,[product=std::move(product),entries=std::move(entries),lineage=std::move(lineage),config,control]()mutable {
            sfm::replayObservations(product,entries,config,lineage,control,false);return std::move(product);
          });
        }else {
          if(replay_control_)replay_control_->stage("reconciling identities",true);
          auto product=std::move(*ready_reconstruction_);ready_reconstruction_.reset();
          commitReconstruction(std::move(product));recordReplayMetrics(false);
        }
      }
      if(!reconstruction_.valid() && !ready_reconstruction_ && applied_field_.revision!=pose_tracker_->field().revision)launchReconstruction(finish);
    }while(finish && (reconstruction_.valid() || ready_reconstruction_));
    if(finish && !reconstruction_error_.empty())throw std::runtime_error(reconstruction_error_);
  }catch(const std::exception&e) {
    ready_reconstruction_.reset();recordReplayMetrics(false);reconstruction_error_=e.what();
    RCLCPP_ERROR(get_logger(),"Correction-aware reconstruction failed: %s",e.what());if(finish)throw;
  }
}

void SemanticSfm::setTrajectory(const std::vector<sfm::TimedPose>&poses) {
  path_.poses.clear();graph_.poses.clear();graph_.poses_id.clear();
  for(size_t i=0;i<poses.size();++i) {
    geometry_msgs::msg::PoseStamped pose;pose.header.stamp=rclcpp::Time(poses[i].stamp);pose.header.frame_id=cloud_header_.frame_id;
    const auto&t=poses[i].pose.translation();Eigen::Quaterniond q(poses[i].pose.linear());
    pose.pose.position.x=t.x();pose.pose.position.y=t.y();pose.pose.position.z=t.z();
    pose.pose.orientation.x=q.x();pose.pose.orientation.y=q.y();pose.pose.orientation.z=q.z();pose.pose.orientation.w=q.w();
    path_.poses.push_back(pose);graph_.poses.push_back(pose.pose);graph_.poses_id.push_back(i);
  }
  path_.header=cloud_header_;graph_.header=cloud_header_;
  graph_.map_to_odom=tf2::eigenToTransform(applied_field_.correction(poses.empty()?0:poses.back().stamp)).transform;
}

void SemanticSfm::commitReconstruction(sfm::ReplayProduct product) {
  map_->maintain();sfm::collectAliases(*map_,region_aliases_);
  region_transfer_=sfm::preserveRegionIdentity(product,*map_,region_aliases_);
  object_transfer_=product.map->transferObjectIdentity(*map_,region_transfer_.correspondences);
  correction_object_merges_+=object_transfer_.merges;correction_object_splits_+=object_transfer_.splits;
  for(const auto &[from,to]:region_transfer_.aliases)region_aliases_[from]=sfm::canonicalRegion(to,region_aliases_);
  correction_merges_+=region_transfer_.merges;correction_splits_+=region_transfer_.splits;
  map_=std::move(product.map);depth_consistency_=std::move(product.gate);applied_field_=std::move(product.field);
  observation_regions_=std::move(product.assignments);
  map_->setQuery(get_parameter("query_embedding").as_double_array());feature_rows_=map_->featureCount();
  ++reconstruction_count_;replayed_observations_+=product.count;reconstruction_error_.clear();
  advanceRevision();setTrajectory(product.trajectory);
  path_pub_->publish(path_);graph_pub_->publish(graph_);publishCloud();
  RCLCPP_INFO(get_logger(),"Committed map revision %lu with pose revision %lu: %zu observations replayed, %zu region merges, %zu splits",
    map_revision_,applied_field_.revision,product.count,region_transfer_.merges,region_transfer_.splits);
}

void SemanticSfm::advanceRevision(const std_msgs::msg::Header*source) {
  auto previous=rclcpp::Time(cloud_header_.stamp).nanoseconds();
  if(source)cloud_header_=*source;
  if(correction_enabled_)cloud_header_.frame_id=optimized_frame_;
  auto stamp=rclcpp::Time(cloud_header_.stamp).nanoseconds();
  if(stamp<=previous && !cloud_header_.frame_id.empty())cloud_header_.stamp=rclcpp::Time(previous+1);
  ++map_revision_;
}

void SemanticSfm::publishRevision() {
  if(!revision_pub_ || cloud_header_.frame_id.empty() || !rclcpp::ok(get_node_base_interface()->get_context()))return;
  sfm::msg::MapRevision message;message.header=cloud_header_;message.map_revision=map_revision_;message.pose_revision=applied_field_.revision;
  message.observations=journal_?journal_->entries().size():processed_;message.rebuilding=reconstruction_.valid() || ready_reconstruction_.has_value() || (correction_enabled_ && applied_field_.revision!=pose_tracker_->field().revision);
  message.status=!cache_error_.empty()?cache_error_:!reconstruction_error_.empty()?reconstruction_error_:message.rebuilding?"rebuilding":"consistent";revision_pub_->publish(message);
}

bool SemanticSfm::save() {
    try {
      finishObservation();
      if (output_dir_.empty())return true;
      if(!cache_error_.empty())throw std::runtime_error(cache_error_);
      pollReconstruction(true);
      if(last_saved_frames_==processed_ && last_saved_revision_==map_revision_)return true;
      if (processed_ == 0) throw std::runtime_error("No valid frames processed; no map to export");
      RCLCPP_INFO(get_logger(),"Exporting consistent RGB/semantic map and scene graph at pose revision %lu",applied_field_.revision);
      map_->maintain();sfm::collectAliases(*map_,region_aliases_);feature_rows_=map_->featureCount();advanceRevision();
      path_.header=cloud_header_;graph_.header=cloud_header_;publishCloud();
      std::ostringstream name;name<<"revision-"<<std::setw(20)<<std::setfill('0')<<map_revision_;
      const auto root=std::filesystem::path(output_dir_);auto final=root/"revisions"/name.str();auto staging=final;staging+=".tmp";
      if(std::filesystem::exists(staging))std::filesystem::remove_all(staging);
      std::filesystem::create_directories(staging);const auto destination=staging.string();
      const auto scene=map_->scene();const auto saved_cloud = map_->cloud(&scene);
      const auto featured=std::count_if(saved_cloud.begin(),saved_cloud.end(),[](const auto&p){return p.feature_id!=0;});
      const auto labeled = std::count_if(saved_cloud.begin(), saved_cloud.end(), [](const auto &point) { return point.label != 0; });
      if (pcl::io::savePCDFileBinary(destination + "/map.pcd", saved_cloud) != 0) {
        throw std::runtime_error("PCD export failed");
      }
      std::ofstream trajectory(destination + "/trajectory.tum");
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
        std::ofstream archive(destination+"/region_features.f32",std::ios::binary|std::ios::trunc);
        archive.write(reinterpret_cast<const char *>(features.data()),features.size()*sizeof(float));archive.close();
        if(!archive)throw std::runtime_error("Fused feature table export failed");
        std::ofstream metadata(destination+"/features.yaml");
        metadata << "schema_version: 7\nmap_revision: " << map_revision_ << "\npose_revision: " << applied_field_.revision << "\nembedding_dim: " << embedding_dimension_ << "\nembedding_model: " << embedding_model_ << "\nfeature_rows: " << feature_rows_
          << "\nfeature_index_field: feature_id\nindex_base: 1\nunknown_id: 0\n"
          << "storage: little-endian float32 row-major unit-normalized\n"
          << "semantic_confidence: bounded weighted temporal agreement\n"
          << "region_policy: geometry-and-feature-associated groups; not guaranteed object instances\n"
          << "persistent_region_field: region_id\nscene_graph: scene_graph.json\n"
          << "object_id_field: object_id\nobject_features: object_features.f32\nobject_feature_rows: " << scene.objects.size() << "\nquery_embedding: [";
        const auto query=get_parameter("query_embedding").as_double_array();
        for(size_t i=0;i<query.size();++i){if(i)metadata<<", ";metadata<<std::setprecision(17)<<query[i];}
        metadata << "]\n";metadata.close();
        if(!metadata)throw std::runtime_error("Feature metadata export failed");
      }
      saveScene(scene,destination);
      const auto &fusion=map_->stats();const auto &gate=depth_consistency_->stats();
      std::ofstream report(destination + "/run.json");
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
        << ",\n  \"cuda_geometry_enabled\": " << (cuda_geometry_?"true":"false")
        << ",\n  \"feature_rows\": " << feature_rows_
        << ",\n  \"scene_regions\": " << scene.regions.size()
        << ",\n  \"scene_relations\": " << scene.relations.size()
        << ",\n  \"scene_objects\": " << scene.objects.size()
        << ",\n  \"object_relations\": " << scene.object_relations.size()
        << ",\n  \"object_groups_merged\": " << map_->objects().merges()
        << ",\n  \"object_groups_split\": " << map_->objects().splits()
        << ",\n  \"pending_object_links\": " << map_->objects().pending()
        << ",\n  \"object_candidate_capacity_drops\": " << map_->objects().dropped()
        << ",\n  \"objects_merged_after_correction\": " << correction_object_merges_
        << ",\n  \"objects_split_after_correction\": " << correction_object_splits_
        << ",\n  \"candidate_voxels\": " << map_->candidateCount()
        << ",\n  \"predicted_surfaces_promoted\": " << fusion.promoted
        << ",\n  \"candidates_expired\": " << fusion.expired
        << ",\n  \"candidate_capacity_drops\": " << fusion.dropped_candidates
        << ",\n  \"surfaces_removed_by_contradiction\": " << fusion.contradicted
        << ",\n  \"regions_merged\": " << fusion.merged
        << ",\n  \"feature_entries_removed\": " << fusion.removed_features
        << ",\n  \"depth_boundary_rejections\": " << gate.boundary
        << ",\n  \"depth_temporal_rejections\": " << gate.temporal
        << ",\n  \"depth_lidar_anchor_rejections\": " << gate.anchor
        << ",\n  \"map_revision\": " << map_revision_
        << ",\n  \"pose_revision\": " << applied_field_.revision
        << ",\n  \"pose_correction_enabled\": " << (correction_enabled_?"true":"false")
        << ",\n  \"cached_observations\": " << (journal_?journal_->entries().size():0)
        << ",\n  \"observation_cache_bytes\": " << (journal_?journal_->bytes():0)
        << ",\n  \"reconstruction_rebuilds\": " << reconstruction_count_
        << ",\n  \"replayed_observations\": " << replayed_observations_
        << ",\n  \"cancelled_reconstructions\": " << cancelled_reconstructions_
        << ",\n  \"reconstruction_seconds\": " << replay_totals_.elapsed_seconds
        << ",\n  \"reconstruction_read_seconds\": " << replay_totals_.read_seconds
        << ",\n  \"reconstruction_geometry_seconds\": " << replay_totals_.geometry_seconds
        << ",\n  \"reconstruction_fusion_seconds\": " << replay_totals_.fusion_seconds
        << ",\n  \"reconstruction_read_wait_seconds\": " << replay_totals_.wait_seconds
        << ",\n  \"reconstruction_prefetch_peak_bytes\": " << replay_totals_.peak_queue_bytes
        << ",\n  \"reconstruction_prefetch_peak_frames\": " << replay_totals_.peak_queued
        << ",\n  \"regions_merged_after_correction\": " << correction_merges_
        << ",\n  \"regions_split_after_correction\": " << correction_splits_
        << ",\n  \"embedding_dim\": " << (gpu_semantics_ ? embedding_dimension_ : 0) << "\n}\n";
      report.close();
      if (!report) throw std::runtime_error("Report export failed");
      std::filesystem::rename(staging,final);
      for(const auto&entry:std::filesystem::directory_iterator(final))if(entry.is_regular_file()) {
        auto link=root/entry.path().filename();auto target=std::filesystem::path("current")/entry.path().filename();
        if(std::filesystem::is_symlink(link)) {if(std::filesystem::read_symlink(link)!=target)throw std::runtime_error("Unexpected export symlink target");}
        else if(std::filesystem::exists(link))throw std::runtime_error("Refusing to overwrite an unrelated export file");
        else std::filesystem::create_symlink(target,link);
      }
      auto next=root/"current.next";
      if(std::filesystem::is_symlink(next))std::filesystem::remove(next);
      else if(std::filesystem::exists(next))throw std::runtime_error("Unexpected current.next export path");
      std::filesystem::create_directory_symlink(std::filesystem::path("revisions")/name.str(),next);
      std::filesystem::rename(next,root/"current");
      last_saved_frames_ = processed_;last_saved_revision_=map_revision_;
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
  const auto scene=map_->scene();pcl::toROSMsg(map_->cloud(&scene),*cloud);cloud->header=cloud_header_;cloud_pub_->publish(std::move(cloud));
  publishScene(scene);publishRevision();
}

void SemanticSfm::publishScene(const sfm::Scene &scene) {
  sfm::msg::SceneGraph message;message.header=cloud_header_;message.map_revision=map_revision_;message.pose_revision=applied_field_.revision;
  auto point=[](const Eigen::Vector3d&v){geometry_msgs::msg::Point p;p.x=v.x();p.y=v.y();p.z=v.z();return p;};
  std::map<uint32_t,geometry_msgs::msg::Point> centres;
  for(const auto&n:scene.regions) {
    sfm::msg::SceneRegion r;r.region_id=n.id;r.object_id=n.object_id;r.feature_id=n.feature_id;r.centroid=point(n.centroid);
    r.minimum=point(n.minimum);r.maximum=point(n.maximum);r.voxel_count=n.voxel_count;r.observations=n.observations;
    r.semantic_agreement=n.agreement;r.depth_weight=n.depth_weight;centres[n.id]=r.centroid;message.regions.push_back(r);
  }
  for(const auto&e:scene.relations){sfm::msg::SceneRelation r;r.source=e.source;r.target=e.target;r.relation="near";r.observations=e.observations;message.relations.push_back(r);}
  for(const auto&o:scene.objects) {
    sfm::msg::SceneObject node;node.object_id=o.id;node.feature_id=o.feature_id;node.region_ids=o.regions;
    node.centroid=point(o.centroid);node.minimum=point(o.minimum);node.maximum=point(o.maximum);
    node.voxel_count=o.voxel_count;node.observations=o.observations;node.semantic_agreement=o.agreement;
    node.depth_weight=o.depth_weight;node.query_score=o.query_score;message.objects.push_back(std::move(node));
  }
  for(const auto&e:scene.object_relations){sfm::msg::SceneRelation r;r.source=e.source;r.target=e.target;r.relation="near";r.observations=e.observations;message.object_relations.push_back(r);}
  scene_pub_->publish(message);
  if(!scene_markers_pub_->get_subscription_count())return;
  visualization_msgs::msg::MarkerArray markers;
  visualization_msgs::msg::Marker clear;clear.header=cloud_header_;clear.action=clear.DELETEALL;markers.markers.push_back(clear);
  visualization_msgs::msg::Marker nodes;nodes.header=cloud_header_;nodes.ns="objects";nodes.id=0;nodes.type=nodes.SPHERE_LIST;nodes.action=nodes.ADD;
  nodes.pose.orientation.w=1;nodes.scale.x=nodes.scale.y=nodes.scale.z=.15;
  centres.clear();for(const auto&n:scene.objects) {
    centres[n.id]=point(n.centroid);nodes.points.push_back(centres.at(n.id));uint32_t hash=n.id*0x9e3779b9u;hash^=hash>>16;hash*=0x85ebca6bu;hash^=hash>>13;
    std_msgs::msg::ColorRGBA c;c.r=(64+(hash&255)%192)/255.f;c.g=(64+((hash>>8)&255)%192)/255.f;c.b=(64+((hash>>16)&255)%192)/255.f;c.a=1;nodes.colors.push_back(c);
  }
  markers.markers.push_back(nodes);
  visualization_msgs::msg::Marker edges;edges.header=cloud_header_;edges.ns="near";edges.id=1;edges.type=edges.LINE_LIST;edges.action=edges.ADD;
  edges.pose.orientation.w=1;edges.scale.x=.015;edges.color.r=edges.color.g=edges.color.b=.7;edges.color.a=.7;
  for(const auto&e:scene.object_relations){edges.points.push_back(centres.at(e.source));edges.points.push_back(centres.at(e.target));}
  markers.markers.push_back(edges);scene_markers_pub_->publish(markers);
}

void SemanticSfm::saveScene(const sfm::Scene &scene,const std::string&destination) {
  std::ofstream output(destination+"/scene_graph.json");output<<std::setprecision(9);
  auto vector=[&](const Eigen::Vector3d&v){output<<'['<<v.x()<<','<<v.y()<<','<<v.z()<<']';};
  output<<"{\n  \"schema_version\": 1,\n  \"map_revision\": "<<map_revision_<<",\n  \"pose_revision\": "<<applied_field_.revision<<",\n  \"coordinate_frame\": "<<jsonString(cloud_header_.frame_id)<<",\n  \"region_id_field\": \"region_id\",\n  \"regions\": [";
  for(size_t i=0;i<scene.regions.size();++i) {
    const auto&n=scene.regions[i];if(i)output<<',';
    output<<"\n    {\"region_id\":"<<n.id<<",\"object_id\":"<<n.object_id<<",\"feature_id\":"<<n.feature_id<<",\"centroid\":";vector(n.centroid);
    output<<",\"minimum\":";vector(n.minimum);output<<",\"maximum\":";vector(n.maximum);
    output<<",\"voxel_count\":"<<n.voxel_count<<",\"observations\":"<<n.observations<<",\"semantic_agreement\":"<<n.agreement<<",\"depth_weight\":"<<n.depth_weight<<'}';
  }
  output<<"\n  ],\n  \"relations\": [";
  for(size_t i=0;i<scene.relations.size();++i) {
    const auto&e=scene.relations[i];if(i)output<<',';
    output<<"\n    {\"source\":"<<e.source<<",\"target\":"<<e.target<<",\"relation\":\"near\",\"observations\":"<<e.observations<<'}';
  }
  output<<"\n  ],\n  \"object_id_field\":\"object_id\",\n  \"object_feature_table\":\"object_features.f32\",\n  \"embedding_dim\":"<<embedding_dimension_<<",\n  \"objects\":[";
  std::ofstream features(destination+"/object_features.f32",std::ios::binary);
  for(size_t i=0;i<scene.objects.size();++i) {
    const auto&o=scene.objects[i];if(i)output<<',';
    output<<"\n    {\"object_id\":"<<o.id<<",\"feature_id\":"<<o.feature_id<<",\"region_ids\":[";
    for(size_t j=0;j<o.regions.size();++j){if(j)output<<',';output<<o.regions[j];}
    output<<"],\"centroid\":";vector(o.centroid);output<<",\"minimum\":";vector(o.minimum);output<<",\"maximum\":";vector(o.maximum);
    output<<",\"voxel_count\":"<<o.voxel_count<<",\"observations\":"<<o.observations<<",\"semantic_agreement\":"<<o.agreement<<",\"depth_weight\":"<<o.depth_weight<<",\"query_score\":"<<o.query_score<<'}';
    features.write(reinterpret_cast<const char*>(o.embedding.data()),o.embedding.size()*sizeof(float));
  }
  features.close();if(!features)throw std::runtime_error("Object feature export failed");
  output<<"\n  ],\n  \"object_relations\":[";
  for(size_t i=0;i<scene.object_relations.size();++i){const auto&e=scene.object_relations[i];if(i)output<<',';
    output<<"{\"source\":"<<e.source<<",\"target\":"<<e.target<<",\"relation\":\"near\",\"observations\":"<<e.observations<<'}';}
  output<<"]\n}\n";output.close();if(!output)throw std::runtime_error("Scene graph export failed");
  std::ofstream config(destination+"/fusion.yaml");
  config<<"schema_version: 1\npolicy: multi_view_confirmation_and_geometry_feature_regions\n";
  for(const auto&name:{"prediction_confirmation_views","semantic_confirmation_views","max_candidate_voxels","candidate_ttl_frames","fusion_maintenance_interval","max_scene_edges",
      "object_confirmation_views","object_association_cosine","object_max_extent","confirmation_baseline","depth_consistency_absolute","depth_consistency_relative","surface_normal_cosine","surface_contradiction_limit",
      "association_cosine","association_overlap","minimum_semantic_agreement","leaf_size","max_voxels","max_feature_regions",
      "reconstruction_prefetch_frames","reconstruction_prefetch_mib","reconstruction_debounce_seconds","use_cuda_geometry","enable_pose_correction","optimized_frame","pose_history_samples","pose_history_max_gap","observation_cache_gib"})
    config<<name<<": "<<get_parameter(name).value_to_string()<<'\n';
  config<<"depth_weight_is_calibrated_uncertainty: false\nrelations: [near]\n";config.close();if(!config)throw std::runtime_error("Fusion configuration export failed");
  std::ofstream revision(destination+"/revision.json");revision<<std::setprecision(17);
  revision<<"{\n  \"schema_version\":1,\n  \"map_revision\":"<<map_revision_<<",\n  \"pose_revision\":"<<applied_field_.revision
    <<",\n  \"coordinate_frame\":"<<jsonString(cloud_header_.frame_id)<<",\n  \"source_frame\":"<<jsonString(input_frame_)
    <<",\n  \"source_body\":"<<jsonString(input_body_)<<",\n  \"correction_body\":"<<jsonString(correction_body_)<<",\n  \"observations\":"<<(journal_?journal_->entries().size():0)
    <<",\n  \"cache_bytes\":"<<(journal_?journal_->bytes():0)<<",\n  \"cache_relative_to_run\":"
    <<jsonString(journal_?std::filesystem::relative(journal_->directory(),output_dir_).string():"")
    <<",\n  \"interpolation\":\"linear translation and quaternion slerp of map-from-odometry corrections; endpoint hold\",\n  \"correction_anchors\":[";
  for(size_t i=0;i<applied_field_.anchors.size();++i) {
    const auto&a=applied_field_.anchors[i];if(i)revision<<',';revision<<"{\"stamp_ns\":"<<a.stamp<<",\"matrix_column_major\":[";
    for(int j=0;j<16;++j){if(j)revision<<',';revision<<a.pose.matrix().data()[j];}revision<<"]}";
  }
  revision<<"],\n  \"region_correspondences\":[";
  for(size_t i=0;i<region_transfer_.correspondences.size();++i) {
    const auto&c=region_transfer_.correspondences[i];if(i)revision<<',';
    revision<<"{\"previous_region_id\":"<<c.previous<<",\"current_region_id\":"<<c.current<<",\"shared_observations\":"<<c.observations<<'}';
  }
  revision<<"],\n  \"object_correspondences\":[";
  for(size_t i=0;i<object_transfer_.correspondences.size();++i){const auto&c=object_transfer_.correspondences[i];if(i)revision<<',';
    revision<<"{\"previous_object_id\":"<<c.previous<<",\"current_object_id\":"<<c.current<<",\"shared_observations\":"<<c.observations<<'}';}
  revision<<"],\n  \"region_aliases\":[";bool first=true;
  for(const auto &[from,to]:region_aliases_){if(!first)revision<<',';first=false;revision<<'['<<from<<','<<sfm::canonicalRegion(to,region_aliases_)<<']';}
  revision<<"],\n  \"observation_region_lineage\":\"observation_regions.u32\",\n  \"lineage_layout\":\"little-endian uint64 frame_count; per frame uint32 region_count and that many uint32 persistent IDs\"\n}\n";revision.close();if(!revision)throw std::runtime_error("Reconstruction revision export failed");
  std::ofstream lineage(destination+"/observation_regions.u32",std::ios::binary);uint64_t count=observation_regions_.size();lineage.write(reinterpret_cast<const char*>(&count),sizeof(count));
  for(const auto&frame:observation_regions_){uint32_t size=frame.size();lineage.write(reinterpret_cast<const char*>(&size),sizeof(size));lineage.write(reinterpret_cast<const char*>(frame.data()),frame.size()*sizeof(uint32_t));}
  lineage.close();if(!lineage)throw std::runtime_error("Observation lineage export failed");
}

void SemanticSfm::process(const Image::ConstSharedPtr &rgb, const Image::ConstSharedPtr &depth,
               const Odom::ConstSharedPtr &odom) {
    try {
      pollReconstruction();
      if (processed_ >= max_frames_) throw std::runtime_error("max_frames reached; stop playback and export");
      if (!info_) throw std::runtime_error("Waiting for CameraInfo");
      if (rgb->header.frame_id.empty() || odom->child_frame_id.empty() || odom->header.frame_id.empty()) {
        throw std::runtime_error("RGB and odometry must name their coordinate frames");
      }
      if (depth->header.frame_id != rgb->header.frame_id || info_->header.frame_id != rgb->header.frame_id ||
          info_->width != rgb->width || info_->height != rgb->height) {
        throw std::runtime_error("Depth and CameraInfo must be registered to the RGB optical frame and dimensions");
      }
      if (!input_frame_.empty() && (input_frame_ != odom->header.frame_id || input_body_ != odom->child_frame_id)) {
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
      input_frame_=odom->header.frame_id;input_body_=odom->child_frame_id;
      if(correction_enabled_ && !correction_source_.empty() && correction_source_!=input_frame_)
        throw std::runtime_error("Correction and image odometry must share the original world frame");
      const Eigen::Isometry3d original_pose=world_from_body*body_from_camera;
      const int64_t stamp=rclcpp::Time(rgb->header.stamp).nanoseconds();
      const Eigen::Isometry3d pose=correction_enabled_?applied_field_.apply(stamp,original_pose):original_pose;
      auto color = cv_bridge::toCvShare(rgb, "bgr8");
      cv_bridge::CvImageConstPtr depth_cv;
      cv::Mat depth_weight,depth_source,prediction;
#ifdef SFM_WITH_TENSORRT
      std::shared_ptr<const sfm_perception::DepthFrame> device_depth;
      std::shared_ptr<const sfm_perception::Frame> device_semantic;
      sfm_perception::DeviceGeometryInput geometry_input;
      if(gpu_depth_) {
        auto stamp=rclcpp::Time(rgb->header.stamp).nanoseconds();auto found=depth_frames_.find(stamp);
        if(found==depth_frames_.end())throw std::runtime_error("GPU depth frame expired before pose synchronization");
        device_depth=found->second;
        const auto&storage=*device_depth->gpu;
        geometry_input.depth=storage.depth;geometry_input.weight=storage.weight;geometry_input.source=storage.source;
        geometry_input.prediction=storage.prediction;geometry_input.bgr=storage.bgr;geometry_input.depth_ready=storage.ready;
        depth_frames_.erase(found);
        depth_cv=std::make_shared<cv_bridge::CvImage>(rgb->header,"32FC1",cv::Mat{});
        if(!cuda_geometry_) {
          auto dense=sfm_perception::downloadDepth(*device_depth);
          depth_cv=std::make_shared<cv_bridge::CvImage>(rgb->header,"32FC1",dense.depth);
          depth_weight=std::move(dense.weight);depth_source=std::move(dense.source);prediction=std::move(dense.prediction);
        }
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
        device_semantic=found->second;
        geometry_input.regions=device_semantic->gpu->regions;geometry_input.regions_ready=device_semantic->gpu->ready;
        auto semantic = sfm_perception::download(*device_semantic,!cuda_geometry_);
        semantic_frames_.erase(found);
        regions = std::move(semantic.regions);
        embeddings = std::move(semantic.embeddings); confidence = std::move(semantic.confidence);
      }
#endif
      // Rectified pinhole images are required. P includes rectified focal lengths/principal point.
      const auto &p = info_->p;
      cv::Mat metric_depth;
      if(depth_cv->image.type()==CV_16UC1)depth_cv->image.convertTo(metric_depth,CV_32FC1,.001);
      else metric_depth=depth_cv->image;
      if(!metric_depth.empty() && depth_weight.empty())depth_weight=cv::Mat(metric_depth.size(),CV_32FC1,cv::Scalar(1));
      if(!metric_depth.empty() && depth_source.empty())depth_source=cv::Mat(metric_depth.size(),CV_8UC1,cv::Scalar(1));
      sfm::ObservationRecord observation;
      observation.embedding_dimension=embedding_dimension_;
      observation.stamp=stamp;observation.original_pose=original_pose;observation.camera_frame=rgb->header.frame_id;
      observation.fx=p[0];observation.fy=p[5];observation.cx=p[2];observation.cy=p[6];
      observation.bgr=color->image;observation.depth=metric_depth;observation.weight=depth_weight;observation.source=depth_source;
      observation.prediction=prediction;observation.regions=regions;observation.labels=labels;observation.embeddings=embeddings;observation.confidence=confidence;
      auto geometry=depth_consistency_->prepare(observation,pose,stride_,min_depth_,max_depth_,overlay_pub_->get_subscription_count()>0
#ifdef SFM_WITH_TENSORRT
        ,geometry_input
#endif
      );
      if(cuda_geometry_) {
        observation.depth=geometry.view.depth;observation.weight=geometry.raw_weight;observation.source=geometry.view.source;
        observation.prediction=geometry.raw_prediction;observation.regions=geometry.raw_regions;
      }
      pending_observation_=PendingObservation{rgb,depth,odom->header.frame_id,std::move(observation),std::move(geometry)};
      fusion_timer_->reset();
      // Return to release the adapted inference frames before CPU voxel/object
      // fusion, journal compression and publishing. The pending job owns only
      // host data and a pinned geometry output, never a model-pool slot.
    } catch (const std::exception &e) {
      ++rejected_;
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Frame rejected: %s", e.what());
    }
}

void SemanticSfm::finishObservation() {
  if(fusion_timer_)fusion_timer_->cancel();
  if(!pending_observation_)return;
  auto pending=std::move(*pending_observation_);pending_observation_.reset();
  try {
      const auto&rgb=pending.rgb;
      auto&observation=pending.record;
      const auto&regions=observation.regions;const auto&labels=observation.labels;
      const auto&pose=pending.geometry.view.pose;const auto stamp=observation.stamp;
      sfm::integrateObservation(*map_,observation,pending.geometry);
      sfm::collectAliases(*map_,region_aliases_);
      if(journal_) {
        observation.prior_regions=map_->lastAssociations();for(auto&id:observation.prior_regions)if(id)id=sfm::canonicalRegion(id,region_aliases_);
        try {journal_->append(observation);observation_regions_.push_back(observation.prior_regions);}catch(const std::exception&e){cache_error_=e.what();RCLCPP_FATAL(get_logger(),"Correction history cannot be retained: %s",e.what());rclcpp::shutdown();throw;}
      }
      if (gpu_semantics_) {
        feature_rows_=map_->featureCount();
        if(map_->objects().dropped())RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),10000,"Object evidence capacity reached; some new grouping candidates were skipped");
        if(map_->featureSaturated())RCLCPP_WARN_THROTTLE(get_logger(),*get_clock(),10000,"Feature bank capacity reached; new groups remain unknown");
      }
      if (labels_pub_->get_subscription_count())
        labels_pub_->publish(*cv_bridge::CvImage(rgb->header, gpu_semantics_?"16UC1":"mono8", gpu_semantics_?regions:labels).toImageMsg());
      if (overlay_pub_->get_subscription_count()) {
        cv::Mat overlay = pending.geometry.overlay.empty()?observation.bgr.clone():pending.geometry.overlay;
        if(pending.geometry.overlay.empty())for (int v=0;v<labels.rows;++v) for (int u=0;u<labels.cols;++u) {
          const auto label=regions.empty()?uint16_t(labels.at<uint8_t>(v,u)):regions.at<uint16_t>(v,u);
          if (label) overlay.at<cv::Vec3b>(v,u) = .5*overlay.at<cv::Vec3b>(v,u) +
            .5*cv::Vec3b((label*67)%192+63,(label*131)%192+63,(label*43)%192+63);
        }
        if(gpu_semantics_)cv::putText(overlay,"Automatic regions (frame-local colors)",cv::Point(8,20),
          cv::FONT_HERSHEY_SIMPLEX,.5,cv::Scalar(255,255,255),1,cv::LINE_AA);
        overlay_pub_->publish(*cv_bridge::CvImage(rgb->header, "bgr8", overlay).toImageMsg());
      }
      advanceRevision(&rgb->header);if(!correction_enabled_)cloud_header_.frame_id=pending.world_frame;
      geometry_msgs::msg::PoseStamped camera_pose;
      camera_pose.header = rgb->header;camera_pose.header.frame_id=cloud_header_.frame_id;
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
      graph_.map_to_odom=tf2::eigenToTransform(applied_field_.correction(stamp)).transform;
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
