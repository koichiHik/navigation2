// Copyright (c) 2026
// SPDX-License-Identifier: Apache-2.0
#ifndef NAV2_COSTMAP_2D__PLANNING_OBSERVATION_STATUS_HPP_
#define NAV2_COSTMAP_2D__PLANNING_OBSERVATION_STATUS_HPP_

namespace nav2_costmap_2d
{
// Optional interface for dynamically loaded layers. Keep it header-only so a
// planner does not load liblayers before pluginlib establishes factory ownership.
// The existing Layer interface and ABI remain unchanged.
class PlanningObservationStatus
{
public:
  virtual ~PlanningObservationStatus() = default;
  virtual bool canPlanWithoutFreshObservation() const = 0;
};
}  // namespace nav2_costmap_2d
#endif  // NAV2_COSTMAP_2D__PLANNING_OBSERVATION_STATUS_HPP_
