#pragma once
#include <array>
#include <cmath>
#include <map>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace sfm_frames {
struct StaticEdge {
  std::string parent, child;
  std::array<double, 3> translation;
  std::array<double, 4> quaternion;  // xyzw, maps child coordinates into parent
};
inline void validate(const std::vector<StaticEdge> &edges) {
  std::map<std::string, std::string> parents;
  for (const auto &edge : edges) {
    for (const auto &frame : {edge.parent, edge.child}) {
      if (frame.empty() || frame.front() == '/' || frame.find_first_of(" \t\r\n") != std::string::npos) {
        throw std::invalid_argument("TF frames must be nonempty, have no whitespace or leading slash");
      }
    }
    if (edge.parent == edge.child || !parents.emplace(edge.child, edge.parent).second) {
      throw std::invalid_argument("A static TF child must have exactly one distinct parent");
    }
    for (double value : edge.translation) {
      if (!std::isfinite(value)) throw std::invalid_argument("Non-finite TF translation");
    }
    double norm = 0;
    for (double value : edge.quaternion) {
      if (!std::isfinite(value)) throw std::invalid_argument("Non-finite TF quaternion");
      norm += value * value;
    }
    if (std::abs(std::sqrt(norm) - 1.0) > 1e-3) {
      throw std::invalid_argument("TF quaternion must have unit norm, in xyzw order");
    }
  }
  for (const auto &entry : parents) {
    std::set<std::string> visited;
    auto frame = entry.first;
    while (parents.count(frame)) {
      if (!visited.insert(frame).second) throw std::invalid_argument("Cycle in static TF tree");
      frame = parents.at(frame);
    }
  }
}
}  // namespace sfm_frames
