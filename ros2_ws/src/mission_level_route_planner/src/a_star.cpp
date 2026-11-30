#include "mission_level_route_planner/a_star.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <queue>
#include <utility>
#include <vector>

using namespace std;

namespace mission_level_route_planner
{

AStar::AStar(
  shared_ptr<OccupancyGrid> grid, int connectivity, int max_iterations,
  double timeout_seconds)
: grid_(move(grid)),
  connectivity_(connectivity),
  max_iterations_(max_iterations),
  timeout_seconds_(timeout_seconds)
{
}

PlanResult AStar::execute_pathfinding(const Index & start, const Index & goal)
{
  const auto t0 = chrono::steady_clock::now();
  const auto elapsed = [&t0]() {
      return chrono::duration<double>(chrono::steady_clock::now() - t0).count();
    };

  PlanResult result;
  if (!grid_) {
    result.status = PlanStatus::NO_MAP;
    result.compute_time_s = elapsed();
    return result;
  }
  if (!grid_->in_bounds(start) || !grid_->in_bounds(goal)) {
    result.status = PlanStatus::OUT_OF_BOUNDS;
    result.compute_time_s = elapsed();
    return result;
  }
  if (!grid_->is_free(start)) {
    result.status = PlanStatus::START_BLOCKED;
    result.compute_time_s = elapsed();
    return result;
  }
  if (!grid_->is_free(goal)) {
    result.status = PlanStatus::GOAL_BLOCKED;
    result.compute_time_s = elapsed();
    return result;
  }

  const double inf = numeric_limits<double>::infinity();
  const int count = grid_->cell_count();
  vector<double> dist(count, inf);
  vector<int> parent(count, -1);
  vector<char> done(count, 0);

  using QItem = pair<double, int>;  // estimated total cost, cell id
  priority_queue<QItem, vector<QItem>, greater<QItem>> open;

  const int start_id = grid_->to_id(start);
  const int goal_id = grid_->to_id(goal);
  dist[start_id] = 0.0;
  open.emplace(0.0, start_id);

  while (!open.empty()) {
    if (elapsed() >= timeout_seconds_) {
      result.status = PlanStatus::TIMEOUT;
      result.compute_time_s = elapsed();
      return result;
    }

    const auto [estimated_cost, id] = open.top();
    open.pop();

    if (done[id]) {continue;}
    if (result.nodes_expanded >= max_iterations_) {
      result.status = PlanStatus::MAX_ITERATIONS_REACHED;
      result.compute_time_s = elapsed();
      return result;
    }

    done[id] = 1;
    ++result.nodes_expanded;

    if (id == goal_id) {
      for (int at = goal_id; at != -1; at = parent[at]) {
        result.path.push_back(grid_->from_id(at));
      }
      reverse(result.path.begin(), result.path.end());
      result.status = PlanStatus::OK;
      result.length_m = dist[goal_id];
      result.compute_time_s = elapsed();
      return result;
    }

    const Index node = grid_->from_id(id);
    for (const Index & next : grid_->neighbors(node, connectivity_)) {
      const int next_id = grid_->to_id(next);
      if (done[next_id]) {continue;}

      const double nd = dist[id] + grid_->step_cost(node, next);
      if (nd >= dist[next_id]) {continue;}

      dist[next_id] = nd;
      parent[next_id] = id;

      const double dx = static_cast<double>(next[0] - goal[0]);
      const double dy = static_cast<double>(next[1] - goal[1]);
      const double dz = static_cast<double>(next[2] - goal[2]);
      const double heuristic =
        grid_->resolution() * sqrt(dx * dx + dy * dy + dz * dz);
      open.emplace(nd + heuristic, next_id);
    }
  }

  result.status = PlanStatus::NO_PATH;
  result.compute_time_s = elapsed();
  return result;
}

}  // namespace mission_level_route_planner
