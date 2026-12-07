#include "sfm_frames/tree.hpp"
#include <algorithm>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

namespace sfm_frames {
class StaticTree : public rclcpp::Node {
public:
  explicit StaticTree(const rclcpp::NodeOptions &options) : Node("sfm_frames", options) {
    const auto names = declare_parameter<std::vector<std::string>>("transforms", std::vector<std::string>{});
    std::set<std::string> unique_names;
    std::vector<StaticEdge> edges;
    for (const auto &name : names) {
      if (name.empty() || !unique_names.insert(name).second) {
        throw std::invalid_argument("Transform names must be unique and nonempty");
      }
      StaticEdge edge;
      edge.parent = declare_parameter<std::string>(name + ".parent");
      edge.child = declare_parameter<std::string>(name + ".child");
      const auto t = declare_parameter<std::vector<double>>(name + ".translation");
      const auto q = declare_parameter<std::vector<double>>(name + ".quaternion");
      if (t.size() != 3 || q.size() != 4) throw std::invalid_argument("Expected translation[3], quaternion[4]");
      std::copy(t.begin(), t.end(), edge.translation.begin());
      std::copy(q.begin(), q.end(), edge.quaternion.begin());
      edges.push_back(edge);
    }
    validate(edges);
    broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(this);
    std::vector<geometry_msgs::msg::TransformStamped> messages;
    for (const auto &edge : edges) {
      geometry_msgs::msg::TransformStamped msg;
      msg.header.stamp = now();
      msg.header.frame_id = edge.parent;
      msg.child_frame_id = edge.child;
      auto &t = msg.transform.translation;
      t.x = edge.translation[0]; t.y = edge.translation[1]; t.z = edge.translation[2];
      double norm = 0;
      for (double value : edge.quaternion) norm += value * value;
      norm = std::sqrt(norm);
      auto &q = msg.transform.rotation;
      q.x = edge.quaternion[0] / norm; q.y = edge.quaternion[1] / norm;
      q.z = edge.quaternion[2] / norm; q.w = edge.quaternion[3] / norm;
      messages.push_back(msg);
    }
    if (!messages.empty()) broadcaster_->sendTransform(messages);
    RCLCPP_INFO(get_logger(), "Published %zu calibrated static transforms", messages.size());
  }
private:
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
};
}  // namespace sfm_frames
RCLCPP_COMPONENTS_REGISTER_NODE(sfm_frames::StaticTree)
