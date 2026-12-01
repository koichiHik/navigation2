// Copyright (c) 2026
// SPDX-License-Identifier: Apache-2.0
#ifndef NAV2_COSTMAP_2D__PLANNING_CURRENTNESS_HPP_
#define NAV2_COSTMAP_2D__PLANNING_CURRENTNESS_HPP_

#include <memory>
#include <mutex>

#include "nav2_costmap_2d/costmap_2d_ros.hpp"
#include "nav2_costmap_2d/planning_observation_status.hpp"

namespace nav2_costmap_2d
{
// Retain normal currentness and every non-opted-in layer/filter requirement.
// The overload also allows deterministic tests without starting Costmap2DROS.
inline bool isCurrentForPlanning(LayeredCostmap & costmap)
{
  std::lock_guard<Costmap2D::mutex_t> guard(*costmap.getCostmap()->getMutex());
  if (costmap.isCurrent()) {return true;}
  const auto acceptable = [](const std::shared_ptr<Layer> & layer) {
      if (!layer->isEnabled() || layer->isCurrent()) {return true;}
      const auto * observation = dynamic_cast<const PlanningObservationStatus *>(layer.get());
      return observation && observation->canPlanWithoutFreshObservation();
    };
  for (const auto & layer : *costmap.getPlugins()) {
    if (!acceptable(layer)) {return false;}
  }
  for (const auto & filter : *costmap.getFilters()) {
    if (!acceptable(filter)) {return false;}
  }
  return true;
}

inline bool isCurrentForPlanning(Costmap2DROS & costmap)
{
  const auto layered = costmap.getLayeredCostmap();
  if (!layered) {return false;}
  std::lock_guard<Costmap2D::mutex_t> guard(*layered->getCostmap()->getMutex());
  if (costmap.isCurrent()) {return true;}
  if (!isCurrentForPlanning(*layered)) {return false;}
  // A missing camera must not conceal the existing Costmap robot-pose TF
  // requirement. Use precisely the same lookup and tolerance as updateMap().
  geometry_msgs::msg::PoseStamped pose;
  return costmap.getRobotPose(pose);
}
}  // namespace nav2_costmap_2d
#endif  // NAV2_COSTMAP_2D__PLANNING_CURRENTNESS_HPP_
