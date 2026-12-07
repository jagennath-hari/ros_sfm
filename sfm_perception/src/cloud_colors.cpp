#include <rviz_default_plugins/displays/pointcloud/point_cloud_transformer.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <cstring>
#include <algorithm>

namespace sfm_perception {
class RegionColors : public rviz_default_plugins::PointCloudTransformer {
  bool objects_;
  int field(const sensor_msgs::msg::PointCloud2 &cloud) {
    for(const auto*name:{objects_?"object_id":"region_id","region_id","feature_id"})for(size_t i=0;i<cloud.fields.size();++i)if(cloud.fields[i].name==name &&
       cloud.fields[i].datatype==sensor_msgs::msg::PointField::UINT32 && cloud.fields[i].count==1)return int(i);
    return -1;
  }
public:
  explicit RegionColors(bool objects=false):objects_(objects){}
  uint8_t supports(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud) override {
    return field(*cloud)>=0?Support_Color:Support_None;
  }
  uint8_t score(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &) override{return 0;}
  bool transform(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &cloud,uint32_t mask,
                 const Ogre::Matrix4 &,rviz_default_plugins::V_PointCloudPoint &points) override {
    int index=field(*cloud);if(index<0 || !(mask&Support_Color) || !cloud->width)return false;
    const auto offset=cloud->fields[index].offset;
    if(offset+4>cloud->point_step || points.size()>size_t(cloud->width)*cloud->height)return false;
    for(size_t i=0;i<points.size();++i) {
      size_t pos=(i/cloud->width)*cloud->row_step+(i%cloud->width)*cloud->point_step+offset;
      if(pos+4>cloud->data.size())return false;
      uint32_t id;std::memcpy(&id,cloud->data.data()+pos,4);
#if __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__
      if(cloud->is_bigendian)id=__builtin_bswap32(id);
#else
      if(!cloud->is_bigendian)id=__builtin_bswap32(id);
#endif
      uint32_t hash=id*0x9e3779b9u;hash^=hash>>16;hash*=0x85ebca6bu;hash^=hash>>13;
      auto &c=points[i].color;
      c.r=id?(64+(hash&255)%192)/255.f:.19f;
      c.g=id?(64+((hash>>8)&255)%192)/255.f:.19f;
      c.b=id?(64+((hash>>16)&255)%192)/255.f:.19f;c.a=1;
    }
    return true;
  }
};
class FeatureRegions final:public RegionColors {};
class ObjectRegions final:public RegionColors {public:ObjectRegions():RegionColors(true){}};
}
PLUGINLIB_EXPORT_CLASS(sfm_perception::FeatureRegions,rviz_default_plugins::PointCloudTransformer)

PLUGINLIB_EXPORT_CLASS(sfm_perception::ObjectRegions,rviz_default_plugins::PointCloudTransformer)
