#include <gtest/gtest.h>

#include <memory>

#include "mission_level_route_planner/grid.h"
#include "mission_level_route_planner/mission_planner.h"

using namespace mission_level_route_planner;

TEST(Replanning, NewGoalProducesNewPath)
{
  auto grid = std::make_shared<OccupancyGrid>(20, 10, 1);

  MissionPlanner planner(grid);

  const PlanRequest first_request{
    Waypoint{0.5, 5.5, 0.5},
    Waypoint{5.5, 5.5, 0.5}};

  const PlanResult first_result = planner.plan(first_request);

  ASSERT_TRUE(first_result.success());
  EXPECT_EQ(
    first_result.path.back(),
    grid->to_index(first_request.endPose));

  const PlanRequest second_request{
    first_request.startPose,
    Waypoint{15.5, 5.5, 0.5}};

  const PlanResult second_result = planner.plan(second_request);

  ASSERT_TRUE(second_result.success());
  EXPECT_EQ(
    second_result.path.back(),
    grid->to_index(second_request.endPose));

  EXPECT_NE(first_result.path.back(), second_result.path.back());
}

TEST(Replanning, NewObstacleCanMakeGoalUnreachable)
{
  auto grid = std::make_shared<OccupancyGrid>(20, 10, 1);

  MissionPlanner planner(grid);

  const PlanRequest request{
    Waypoint{0.5, 5.5, 0.5},
    Waypoint{19.5, 5.5, 0.5}};

  const PlanResult initial_result = planner.plan(request);
  ASSERT_TRUE(initial_result.success());

  // Create a wall across the entire map.
  for (int y = 0; y < 10; ++y) {
    grid->block({10, y, 0});
  }

  const PlanResult blocked_result = planner.plan(request);

  EXPECT_EQ(blocked_result.status, PlanStatus::NO_PATH);
  EXPECT_TRUE(blocked_result.path.empty());
}

TEST(Replanning, RemovingObstacleAllowsReplanning)
{
  auto grid = std::make_shared<OccupancyGrid>(20, 10, 1);

  MissionPlanner planner(grid);

  const PlanRequest request{
    Waypoint{0.5, 5.5, 0.5},
    Waypoint{19.5, 5.5, 0.5}};

  for (int y = 0; y < 10; ++y) {
    grid->block({10, y, 0});
  }

  const PlanResult blocked_result = planner.plan(request);
  EXPECT_EQ(blocked_result.status, PlanStatus::NO_PATH);

  // Open a gap in the wall.
  grid->unblock({10, 4, 0});

  const PlanResult replanned_result = planner.plan(request);

  ASSERT_TRUE(replanned_result.success());
  EXPECT_EQ(
    replanned_result.path.back(),
    grid->to_index(request.endPose));

  for (const Index & cell : replanned_result.path) {
    EXPECT_TRUE(grid->is_free(cell));
  }
}
