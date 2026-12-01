// Copyright (c) 2026
// SPDX-License-Identifier: Apache-2.0
#include <memory>

#include "gtest/gtest.h"
#include "nav2_costmap_2d/planning_currentness.hpp"
#include "pluginlib/class_loader.hpp"
#include "rcl/time.h"

namespace nav2_costmap_2d
{
// This file must not include RegionAwareDecayLayer or link liblayers.
TEST(PlanningCurrentnessPlugin, LoadsLayerFactoryBeforeQueryingOptionalInterface)
{
  rclcpp::init(0, nullptr);
  struct Shutdown
  {
    ~Shutdown() {rclcpp::shutdown();}
  } shutdown;
  {
    pluginlib::ClassLoader<Layer> loader("nav2_costmap_2d", "nav2_costmap_2d::Layer");
    rclcpp::NodeOptions options;
    options.parameter_overrides({
      rclcpp::Parameter("obstacles.missing_input_warning_only", true),
      rclcpp::Parameter("obstacles.observation_sources", "camera"),
      rclcpp::Parameter("obstacles.camera.expected_update_rate", 0.3),
      rclcpp::Parameter("obstacles.camera.max_observation_age", 0.3),
      rclcpp::Parameter("obstacles.camera.obstacle_max_range", 10.0)});
    auto node = std::make_shared<nav2_util::LifecycleNode>(
      "planning_currentness_plugin_test", "", options);
    node->declare_parameter("track_unknown_space", false);
    node->declare_parameter("transform_tolerance", 0.0);
    ASSERT_EQ(RCL_RET_OK, rcl_enable_ros_time_override(node->get_clock()->get_clock_handle()));
    ASSERT_EQ(RCL_RET_OK, rcl_set_ros_time_override(
        node->get_clock()->get_clock_handle(), 100000000000LL));
    tf2_ros::Buffer tf(node->get_clock());
    LayeredCostmap map("map", true, false);
    map.resizeMap(10, 10, 1.0, 0.0, 0.0);
    auto layer = loader.createSharedInstance("nav2_costmap_2d::RegionAwareDecayLayer");
    ASSERT_NE(nullptr, layer);
    layer->initialize(&map, "obstacles", &tf, node, nullptr);
    map.addPlugin(layer);
    layer->activate();
    EXPECT_FALSE(map.isCurrent());
    EXPECT_TRUE(isCurrentForPlanning(map));
    const auto * policy = dynamic_cast<const PlanningObservationStatus *>(layer.get());
    ASSERT_NE(nullptr, policy);
    EXPECT_TRUE(policy->canPlanWithoutFreshObservation());
    layer->deactivate();
    EXPECT_FALSE(isCurrentForPlanning(map));
  }
}
}  // namespace nav2_costmap_2d
