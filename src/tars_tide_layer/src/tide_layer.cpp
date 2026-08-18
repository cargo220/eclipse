#include "tars_tide_layer/tide_layer.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

#include "nav2_costmap_2d/costmap_math.hpp"
#include "pluginlib/class_list_macros.hpp"

PLUGINLIB_EXPORT_CLASS(tars_tide_layer::TideLayer, nav2_costmap_2d::Layer)

namespace tars_tide_layer
{

namespace
{
std::vector<std::pair<double, double>> ring_from_line_strip(
  const visualization_msgs::msg::Marker & marker)
{
  std::vector<std::pair<double, double>> ring;
  ring.reserve(marker.points.size());
  for (const auto & pt : marker.points) {
    ring.emplace_back(pt.x, pt.y);
  }
  if (ring.size() >= 2 &&
    std::hypot(
      ring.front().first - ring.back().first,
      ring.front().second - ring.back().second) < 1e-6)
  {
    ring.pop_back();
  }
  return ring;
}

std::vector<RingAabb> boxes_from_rings(
  const std::vector<std::vector<std::pair<double, double>>> & rings)
{
  std::vector<RingAabb> boxes;
  boxes.reserve(rings.size());
  for (const auto & ring : rings) {
    boxes.push_back(ring_aabb(ring));
  }
  return boxes;
}
}  // namespace

TideLayer::TideLayer() = default;

void TideLayer::onInitialize()
{
  auto node = node_.lock();
  if (!node) {
    throw std::runtime_error("TideLayer: node is null");
  }

  node->get_parameter(name_ + "." + "enabled", enabled_);
  node->get_parameter(name_ + "." + "polygon_margin_m", polygon_margin_m_);

  resolution_ = layered_costmap_->getCostmap()->getResolution();
  origin_x_ = layered_costmap_->getCostmap()->getOriginX();
  origin_y_ = layered_costmap_->getCostmap()->getOriginY();
  size_x_ = layered_costmap_->getCostmap()->getSizeInCellsX();
  size_y_ = layered_costmap_->getCostmap()->getSizeInCellsY();

  auto qos = rclcpp::QoS(rclcpp::KeepLast(1)).transient_local().reliable();
  markers_sub_ = node->create_subscription<visualization_msgs::msg::MarkerArray>(
    "/tide/water_polygon_markers", qos,
    [this](const visualization_msgs::msg::MarkerArray::SharedPtr msg) {
      markersCallback(msg);
    });

  current_ = true;

  RCLCPP_INFO(
    node->get_logger(),
    "TideLayer initialized: margin=%.1fm, resolution=%.3f, multi-ring markers",
    polygon_margin_m_, resolution_);
}

void TideLayer::markersCallback(
  const visualization_msgs::msg::MarkerArray::SharedPtr msg)
{
  std::lock_guard<std::mutex> lock(polygon_mutex_);
  std::vector<Ring> incoming;
  incoming.reserve(msg->markers.size());
  for (const auto & marker : msg->markers) {
    if (marker.action == visualization_msgs::msg::Marker::DELETEALL) {
      continue;
    }
    if (marker.action != visualization_msgs::msg::Marker::ADD) {
      continue;
    }
    if (marker.type != visualization_msgs::msg::Marker::LINE_STRIP) {
      continue;
    }
    Ring ring = ring_from_line_strip(marker);
    if (ring.size() >= 3) {
      incoming.push_back(std::move(ring));
    }
  }
  updateRingsCache(std::move(incoming));
}

void TideLayer::updateRingsCache(std::vector<Ring> incoming)
{
  const bool incoming_valid = !incoming.empty();
  if (!incoming_valid) {
    if (polygon_active_ && !polygons_cache_.empty()) {
      last_clear_polygons_ = polygons_cache_;
      last_clear_boxes_ = polygon_boxes_;
      need_clear_ = true;
    }
    polygons_cache_.clear();
    polygon_boxes_.clear();
    polygon_active_ = false;
    return;
  }
  if (polygon_active_ &&
    !polygon_lists_equivalent(polygons_cache_, incoming))
  {
    last_clear_polygons_ = polygons_cache_;
    last_clear_boxes_ = polygon_boxes_;
    need_clear_ = true;
  } else if (!polygon_active_) {
    last_clear_polygons_.clear();
    last_clear_boxes_.clear();
    need_clear_ = false;
  }
  polygons_cache_ = std::move(incoming);
  polygon_boxes_ = boxes_from_rings(polygons_cache_);
  polygon_active_ = true;
}

void TideLayer::updateBounds(
  double /*robot_x*/, double /*robot_y*/, double /*robot_yaw*/,
  double * min_x, double * min_y,
  double * max_x, double * max_y)
{
  std::lock_guard<std::mutex> lock(polygon_mutex_);

  if (!enabled_) {
    return;
  }

  auto * cmap = layered_costmap_->getCostmap();
  if (!cmap) {
    return;
  }
  const double wx0 = cmap->getOriginX();
  const double wy0 = cmap->getOriginY();
  const double wx1 = wx0 + cmap->getSizeInMetersX();
  const double wy1 = wy0 + cmap->getSizeInMetersY();

  auto expand_if_visible = [&](const std::vector<Ring> & rings,
    const std::vector<RingAabb> & boxes)
  {
    for (size_t i = 0; i < rings.size(); ++i) {
      const RingAabb & box = (i < boxes.size()) ? boxes[i] : ring_aabb(rings[i]);
      if (!aabb_intersects_window(
          box, wx0, wy0, wx1, wy1, polygon_margin_m_))
      {
        continue;
      }
      for (const auto & pt : rings[i]) {
        touch(pt.first, pt.second, min_x, min_y, max_x, max_y);
      }
    }
  };

  bool touched = false;
  if (polygon_active_) {
    expand_if_visible(polygons_cache_, polygon_boxes_);
    touched = anyBoxHitsWindow(polygon_boxes_, wx0, wy0, wx1, wy1);
  }
  if (!last_clear_polygons_.empty()) {
    expand_if_visible(last_clear_polygons_, last_clear_boxes_);
    touched = touched ||
      anyBoxHitsWindow(last_clear_boxes_, wx0, wy0, wx1, wy1);
  }
  if (touched) {
    *min_x -= polygon_margin_m_;
    *min_y -= polygon_margin_m_;
    *max_x += polygon_margin_m_;
    *max_y += polygon_margin_m_;
  }
}

void TideLayer::updateCosts(
  nav2_costmap_2d::Costmap2D & master_grid,
  int min_i, int min_j, int max_i, int max_j)
{
  std::lock_guard<std::mutex> lock(polygon_mutex_);

  if (!enabled_) {
    return;
  }

  origin_x_ = layered_costmap_->getCostmap()->getOriginX();
  origin_y_ = layered_costmap_->getCostmap()->getOriginY();
  size_x_ = layered_costmap_->getCostmap()->getSizeInCellsX();
  size_y_ = layered_costmap_->getCostmap()->getSizeInCellsY();

  unsigned char * master_array = master_grid.getCharMap();
  const double wx0 = origin_x_ + min_i * resolution_;
  const double wy0 = origin_y_ + min_j * resolution_;
  const double wx1 = origin_x_ + max_i * resolution_;
  const double wy1 = origin_y_ + max_j * resolution_;

  if (!last_clear_polygons_.empty()) {
    const bool prev_hits = anyBoxHitsWindow(
      last_clear_boxes_, wx0, wy0, wx1, wy1);
    const bool curr_hits = polygon_active_ &&
      anyBoxHitsWindow(polygon_boxes_, wx0, wy0, wx1, wy1);
    if (prev_hits || curr_hits) {
      for (int j = min_j; j < max_j; ++j) {
        for (int i = min_i; i < max_i; ++i) {
          const bool in_prev = hitsAnyRing(
            i, j, last_clear_polygons_, last_clear_boxes_);
          const bool in_curr = polygon_active_ &&
            hitsAnyRing(i, j, polygons_cache_, polygon_boxes_);
          if (should_clear_tide_cell(in_prev, in_curr)) {
            master_array[master_grid.getIndex(i, j)] =
              nav2_costmap_2d::FREE_SPACE;
          }
        }
      }
    }
    last_clear_polygons_.clear();
    last_clear_boxes_.clear();
    need_clear_ = false;
  }

  if (polygon_active_ &&
    anyBoxHitsWindow(polygon_boxes_, wx0, wy0, wx1, wy1))
  {
    for (int j = min_j; j < max_j; ++j) {
      for (int i = min_i; i < max_i; ++i) {
        if (should_mark_tide_cell(
            hitsAnyRing(i, j, polygons_cache_, polygon_boxes_)))
        {
          master_array[master_grid.getIndex(i, j)] =
            nav2_costmap_2d::LETHAL_OBSTACLE;
        }
      }
    }
  }

  current_ = true;
}

void TideLayer::reset()
{
  std::lock_guard<std::mutex> lock(polygon_mutex_);
  polygons_cache_.clear();
  polygon_boxes_.clear();
  last_clear_polygons_.clear();
  last_clear_boxes_.clear();
  polygon_active_ = false;
  need_clear_ = false;
  current_ = false;
}

bool TideLayer::hitsAnyRing(
  int i, int j,
  const std::vector<Ring> & rings,
  const std::vector<RingAabb> & boxes) const
{
  const double wx = origin_x_ + (i + 0.5) * resolution_;
  const double wy = origin_y_ + (j + 0.5) * resolution_;
  for (size_t k = 0; k < rings.size(); ++k) {
    if (k < boxes.size() &&
      !aabb_intersects_window(
        boxes[k], wx, wy, wx, wy, polygon_margin_m_))
    {
      continue;
    }
    if (isInsideOrNearPolygon(wx, wy, rings[k])) {
      return true;
    }
  }
  return false;
}

bool TideLayer::anyBoxHitsWindow(
  const std::vector<RingAabb> & boxes,
  double min_x, double min_y, double max_x, double max_y) const
{
  for (const auto & box : boxes) {
    if (aabb_intersects_window(
        box, min_x, min_y, max_x, max_y, polygon_margin_m_))
    {
      return true;
    }
  }
  return false;
}

bool TideLayer::isInsideOrNearPolygon(
  double wx, double wy,
  const Ring & poly) const
{
  if (poly.size() < 3) {
    return false;
  }
  if (pointInPolygon(wx, wy, poly)) {
    return true;
  }
  if (polygon_margin_m_ > 0.0) {
    return distanceToPolygon(wx, wy, poly) <= polygon_margin_m_;
  }
  return false;
}

bool TideLayer::pointInPolygon(
  double px, double py,
  const Ring & poly) const
{
  bool inside = false;
  const size_t n = poly.size();
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    const double xi = poly[i].first, yi = poly[i].second;
    const double xj = poly[j].first, yj = poly[j].second;

    if (((yi > py) != (yj > py)) &&
      (px < (xj - xi) * (py - yi) / (yj - yi) + xi))
    {
      inside = !inside;
    }
  }
  return inside;
}

double TideLayer::distanceToPolygon(
  double px, double py,
  const Ring & poly) const
{
  double min_dist = std::numeric_limits<double>::max();
  const size_t n = poly.size();

  for (size_t i = 0; i < n; ++i) {
    const size_t j = (i + 1) % n;
    const double x1 = poly[i].first, y1 = poly[i].second;
    const double x2 = poly[j].first, y2 = poly[j].second;

    const double dx = x2 - x1;
    const double dy = y2 - y1;
    const double len_sq = dx * dx + dy * dy;

    double t;
    if (len_sq == 0.0) {
      t = 0.0;
    } else {
      t = std::max(
        0.0, std::min(
          1.0,
          ((px - x1) * dx + (py - y1) * dy) / len_sq));
    }

    const double proj_x = x1 + t * dx;
    const double proj_y = y1 + t * dy;
    const double dist = std::sqrt(
      (px - proj_x) * (px - proj_x) + (py - proj_y) * (py - proj_y));

    if (dist < min_dist) {
      min_dist = dist;
    }
  }

  return min_dist;
}

}  // namespace tars_tide_layer
