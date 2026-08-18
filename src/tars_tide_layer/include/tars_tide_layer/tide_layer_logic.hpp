#ifndef TARS_TIDE_LAYER__TIDE_LAYER_LOGIC_HPP_
#define TARS_TIDE_LAYER__TIDE_LAYER_LOGIC_HPP_

#include <algorithm>
#include <cmath>
#include <utility>
#include <vector>

namespace tars_tide_layer
{

inline bool should_clear_tide_cell(bool in_prev, bool in_curr)
{
  return in_prev && !in_curr;
}

inline bool should_mark_tide_cell(bool in_curr)
{
  return in_curr;
}

inline bool polygons_equivalent(
  const std::vector<std::pair<double, double>> & a,
  const std::vector<std::pair<double, double>> & b,
  double eps = 1e-4)
{
  if (a.size() != b.size()) {
    return false;
  }
  for (size_t i = 0; i < a.size(); ++i) {
    if (std::hypot(a[i].first - b[i].first, a[i].second - b[i].second) > eps) {
      return false;
    }
  }
  return true;
}

inline bool polygon_lists_equivalent(
  const std::vector<std::vector<std::pair<double, double>>> & a,
  const std::vector<std::vector<std::pair<double, double>>> & b,
  double eps = 1e-4)
{
  if (a.size() != b.size()) {
    return false;
  }
  for (size_t i = 0; i < a.size(); ++i) {
    if (!polygons_equivalent(a[i], b[i], eps)) {
      return false;
    }
  }
  return true;
}

struct RingAabb
{
  double min_x{0.0};
  double min_y{0.0};
  double max_x{0.0};
  double max_y{0.0};
  bool valid{false};
};

inline RingAabb ring_aabb(
  const std::vector<std::pair<double, double>> & ring)
{
  RingAabb box;
  if (ring.empty()) {
    return box;
  }
  box.min_x = box.max_x = ring.front().first;
  box.min_y = box.max_y = ring.front().second;
  box.valid = true;
  for (const auto & pt : ring) {
    box.min_x = std::min(box.min_x, pt.first);
    box.max_x = std::max(box.max_x, pt.first);
    box.min_y = std::min(box.min_y, pt.second);
    box.max_y = std::max(box.max_y, pt.second);
  }
  return box;
}

inline bool aabb_intersects_window(
  const RingAabb & box,
  double min_x, double min_y, double max_x, double max_y,
  double margin)
{
  if (!box.valid) {
    return false;
  }
  return !(box.max_x + margin < min_x ||
           box.min_x - margin > max_x ||
           box.max_y + margin < min_y ||
           box.min_y - margin > max_y);
}

}  // namespace tars_tide_layer

#endif  // TARS_TIDE_LAYER__TIDE_LAYER_LOGIC_HPP_