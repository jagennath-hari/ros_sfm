#pragma once
#include "sfm/fusion_types.hpp"
#include <deque>
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace sfm {
struct DepthGateStats {uint64_t boundary{}, temporal{}, anchor{};};
struct FilteredDepth {cv::Mat weight, regions, normals;bool independent{};};

// This executes at the existing CPU/PCL boundary. History contains at most
// three keyframes, not every image or a second global map.
class DepthConsistency {
  struct History {FusionView view;};
  FusionConfig config_;
  std::deque<History> history_;
  Eigen::Isometry3d last_pose_{Eigen::Isometry3d::Identity()};
  bool started_{};
  DepthGateStats stats_;
public:
  explicit DepthConsistency(FusionConfig config):config_(config){}
  const DepthGateStats &stats()const{return stats_;}
  FilteredDepth filter(const FusionView &view,const cv::Mat &prediction={}) {
    if(!view.pose.matrix().allFinite() || !std::isfinite(view.max_depth) || view.max_depth<=0 ||
       !std::isfinite(view.fx) || !std::isfinite(view.fy) || view.fx<=0 || view.fy<=0 || !std::isfinite(view.cx) || !std::isfinite(view.cy) ||
       view.depth.type()!=CV_32FC1 || view.weight.type()!=CV_32FC1 || view.source.type()!=CV_8UC1 ||
       view.depth.size()!=view.weight.size() || view.depth.size()!=view.source.size() ||
       (!view.regions.empty() && (view.regions.type()!=CV_16UC1 || view.regions.size()!=view.depth.size())) ||
       (!prediction.empty() && (prediction.type()!=CV_32FC1 || prediction.size()!=view.depth.size())))
      throw std::invalid_argument("Depth consistency requires registered metric depth, weights and provenance");
    if(!history_.empty()) {
      const auto &old=history_.back().view;
      if(old.depth.size()!=view.depth.size() || old.fx!=view.fx || old.fy!=view.fy || old.cx!=view.cx || old.cy!=view.cy || view.stamp-old.stamp>2.)
        {history_.clear();started_=false;}
    }
    FilteredDepth out{view.weight.clone(),view.regions.clone(),cv::Mat::zeros(view.depth.size(),CV_32FC3),
      !started_ || (view.pose.translation()-last_pose_.translation()).norm()>=config_.view_baseline};
    const int width=view.depth.cols,height=view.depth.rows,tile=32,columns=(width+tile-1)/tile;
    std::vector<std::vector<float>> anchors(columns*((height+tile-1)/tile));
    if(!prediction.empty())for(int y=0;y<height;++y)for(int x=0;x<width;++x) {
      float z=view.depth.at<float>(y,x),p=prediction.at<float>(y,x);
      if((view.source.at<uint8_t>(y,x)&1) && valid(z,view.max_depth))
        anchors[(y/tile)*columns+x/tile].push_back(valid(p,view.max_depth)?std::abs(p-z)/tolerance(z):3.f);
    }
    std::vector<float> anchor_error(anchors.size(),0);
    for(size_t i=0;i<anchors.size();++i)if(anchors[i].size()>=3) {
      auto &a=anchors[i];auto middle=a.begin()+a.size()/2;std::nth_element(a.begin(),middle,a.end());anchor_error[i]=*middle;
    }
    std::vector<Eigen::Isometry3d> previous_from_current;
    for(const auto &old:history_)previous_from_current.push_back(old.view.pose.inverse()*view.pose);
    for(int y=0;y<height;++y)for(int x=0;x<width;++x) {
      float z=view.depth.at<float>(y,x);bool measured=view.source.at<uint8_t>(y,x)&1;
      if(!valid(z,view.max_depth) || !std::isfinite(out.weight.at<float>(y,x)) || out.weight.at<float>(y,x)<=0)
        {out.weight.at<float>(y,x)=0;continue;}
      bool edge=x<1 || y<1 || x+1>=width || y+1>=height;
      if(!edge)for(auto [dx,dy]:std::array<std::pair<int,int>,4>{{{-1,0},{1,0},{0,-1},{0,1}}}) {
        float neighbour=view.depth.at<float>(y+dy,x+dx);
        if(!valid(neighbour,view.max_depth) || std::abs(neighbour-z)>tolerance(z)){edge=true;break;}
      }
      if(!edge) {
        Eigen::Vector3d horizontal=ray(view,x+1,y,view.depth.at<float>(y,x+1))-ray(view,x-1,y,view.depth.at<float>(y,x-1));
        Eigen::Vector3d vertical=ray(view,x,y+1,view.depth.at<float>(y+1,x))-ray(view,x,y-1,view.depth.at<float>(y-1,x));
        Eigen::Vector3d normal=horizontal.cross(vertical);
        if(normal.norm()>1e-8) {normal.normalize();out.normals.at<cv::Vec3f>(y,x)=cv::Vec3f(normal.x(),normal.y(),normal.z());}
      }
      // A mask edge affects semantic evidence, not measured geometry.
      if(!view.regions.empty()) {
        auto id=view.regions.at<uint16_t>(y,x);
        for(auto [dx,dy]:std::array<std::pair<int,int>,4>{{{-2,0},{2,0},{0,-2},{0,2}}}) {
          int u=x+dx,v=y+dy;
          if(u<0 || v<0 || u>=width || v>=height || view.regions.at<uint16_t>(v,u)!=id)
            {out.regions.at<uint16_t>(y,x)=0;break;}
        }
      }
      if(measured)continue;
      if(edge){out.weight.at<float>(y,x)=0;++stats_.boundary;continue;}
      float error=anchor_error[(y/tile)*columns+x/tile];
      if(error>2){out.weight.at<float>(y,x)=0;++stats_.anchor;continue;}
      auto point=ray(view,x,y,z);bool conflict=false;float consistency=1;
      for(size_t i=0;i<history_.size();++i) {
        const auto &old=history_[i].view;Eigen::Vector3d p=previous_from_current[i]*point;
        if(p.z()<=0)continue;
        int u=std::lround(old.fx*p.x()/p.z()+old.cx),v=std::lround(old.fy*p.y()/p.z()+old.cy);
        if(u<0 || v<0 || u>=width || v>=height || old.weight.at<float>(v,u)<=0)continue;
        float observed=old.depth.at<float>(v,u);if(!valid(observed,old.max_depth))continue;
        float residual=p.z()-observed,tol=tolerance(observed);
        // Behind a previously visible surface means occlusion, not a conflict.
        if(residual>tol)continue;
        if(residual < -tol){conflict=true;break;}
        consistency=std::min(consistency,float(1./(1.+std::pow(residual/tol,2))));
      }
      if(conflict){out.weight.at<float>(y,x)=0;++stats_.temporal;continue;}
      auto n=out.normals.at<cv::Vec3f>(y,x);Eigen::Vector3d normal(n[0],n[1],n[2]);
      float angle=normal.norm()>0?std::max(.15,std::abs(normal.dot(point.normalized()))):.5;
      out.weight.at<float>(y,x)*=consistency*angle/(1+std::pow(z/15.,2))/(1+error*error);
      if(out.weight.at<float>(y,x)<.025f)out.weight.at<float>(y,x)=0;
    }
    if(out.independent || history_.empty()) {
      FusionView saved=view;saved.depth=view.depth.clone();saved.weight=out.weight.clone();saved.source=view.source.clone();saved.regions.release();
      history_.push_back({std::move(saved)});while(history_.size()>3)history_.pop_front();
      last_pose_=view.pose;started_=true;
    }
    return out;
  }
private:
  float tolerance(double depth)const{return config_.absolute_tolerance+config_.relative_tolerance*depth;}
  static bool valid(float z,double maximum){return std::isfinite(z) && z>0 && z<=maximum;}
  static Eigen::Vector3d ray(const FusionView &v,int x,int y,float z){return {(x-v.cx)*z/v.fx,(y-v.cy)*z/v.fy,z};}
};
}
