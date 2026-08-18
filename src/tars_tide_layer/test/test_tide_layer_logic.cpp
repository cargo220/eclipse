#include "tars_tide_layer/tide_layer_logic.hpp"

#include <gtest/gtest.h>

TEST(TideLayerLogic, MoveClearsOldMarksNew)
{
  EXPECT_TRUE(tars_tide_layer::should_clear_tide_cell(true, false));
  EXPECT_FALSE(tars_tide_layer::should_clear_tide_cell(true, true));
  EXPECT_FALSE(tars_tide_layer::should_clear_tide_cell(false, false));
  EXPECT_FALSE(tars_tide_layer::should_clear_tide_cell(false, true));
  EXPECT_TRUE(tars_tide_layer::should_mark_tide_cell(true));
  EXPECT_FALSE(tars_tide_layer::should_mark_tide_cell(false));
}

TEST(TideLayerLogic, EquivalentPolygonsSkipClear)
{
  const std::vector<std::pair<double, double>> box_a{
    {0.0, 0.0}, {10.0, 0.0}, {10.0, 10.0}, {0.0, 10.0}};
  const std::vector<std::pair<double, double>> box_b{
    {20.0, 0.0}, {30.0, 0.0}, {30.0, 10.0}, {20.0, 10.0}};
  EXPECT_TRUE(tars_tide_layer::polygons_equivalent(box_a, box_a));
  EXPECT_FALSE(tars_tide_layer::polygons_equivalent(box_a, box_b));
  const std::vector<std::vector<std::pair<double, double>>> list_a{box_a, box_b};
  const std::vector<std::vector<std::pair<double, double>>> list_b{box_a};
  EXPECT_TRUE(tars_tide_layer::polygon_lists_equivalent(list_a, list_a));
  EXPECT_FALSE(tars_tide_layer::polygon_lists_equivalent(list_a, list_b));
}

TEST(TideLayerLogic, AabbRejectsFarWindow)
{
  const std::vector<std::pair<double, double>> ring{
    {1000.0, 1000.0}, {1100.0, 1000.0}, {1100.0, 1100.0}, {1000.0, 1100.0}};
  const auto box = tars_tide_layer::ring_aabb(ring);
  EXPECT_TRUE(box.valid);
  EXPECT_FALSE(
    tars_tide_layer::aabb_intersects_window(
      box, -250.0, -250.0, 250.0, 250.0, 4.0));
  EXPECT_TRUE(
    tars_tide_layer::aabb_intersects_window(
      box, 900.0, 900.0, 1200.0, 1200.0, 4.0));
}
