#include "sfm/semantic_sfm.hpp"

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  try {
    auto node = std::make_shared<sfm::SemanticSfm>();
    rclcpp::spin(node);
    const bool saved = node->save();
    if (rclcpp::ok()) rclcpp::shutdown();
    return saved ? 0 : 1;
  } catch (const std::exception &e) {
    RCLCPP_FATAL(rclcpp::get_logger("sfm"), "%s", e.what());
    if (rclcpp::ok()) rclcpp::shutdown();
    return 1;
  }
}
