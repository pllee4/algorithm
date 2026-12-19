/*
 * mdd.cpp
 *
 * Created on: Oct 15, 2026 21:00
 * Description: Implementation of the MDD builder, see mdd.hpp.
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#include "algorithm/robotics/cbs/mdd.hpp"

#include <algorithm>
#include <array>
#include <limits>
#include <queue>
#include <unordered_map>
#include <unordered_set>

#include "algorithm/robotics/shared_type/constraint_table.hpp"

namespace pllee4::graph {
namespace {
constexpr int kUnreachable = std::numeric_limits<int>::max();
constexpr std::array<int, 4> kDx = {1, -1, 0, 0};
constexpr std::array<int, 4> kDy = {0, 0, 1, -1};

[[nodiscard]] bool InBounds(int x, int y, int width, int height) {
  return x >= 0 && x < width && y >= 0 && y < height;
}

[[nodiscard]] std::vector<Coordinate> FreeNeighbors(
    const Coordinate &location, int width, int height,
    const std::vector<std::vector<bool>> &free) {
  auto neighbors = std::vector<Coordinate>{};
  for (int k = 0; k < 4; ++k) {
    const int nx = location.x + kDx[k];
    const int ny = location.y + kDy[k];
    if (InBounds(nx, ny, width, height) && free[nx][ny])
      neighbors.push_back(Coordinate{nx, ny});
  }
  return neighbors;
}
}  // namespace

std::vector<std::vector<bool>> BuildFreeGrid(
    int width, int height, const std::vector<Coordinate> &obstacles) {
  auto free =
      std::vector<std::vector<bool>>(width, std::vector<bool>(height, true));
  for (const auto &obstacle : obstacles) free[obstacle.x][obstacle.y] = false;
  return free;
}

std::vector<std::vector<int>> ComputeHeuristic(
    const std::vector<std::vector<bool>> &free, const Coordinate &goal) {
  const int width = static_cast<int>(free.size());
  const int height = free.empty() ? 0 : static_cast<int>(free.front().size());
  auto distance = std::vector<std::vector<int>>(
      width, std::vector<int>(height, kUnreachable));
  if (!free[goal.x][goal.y]) return distance;
  distance[goal.x][goal.y] = 0;
  auto frontier = std::queue<Coordinate>{};
  frontier.push(goal);
  while (!frontier.empty()) {
    const auto current = frontier.front();
    frontier.pop();
    for (const auto &neighbor : FreeNeighbors(current, width, height, free)) {
      if (distance[neighbor.x][neighbor.y] != kUnreachable) continue;
      distance[neighbor.x][neighbor.y] = distance[current.x][current.y] + 1;
      frontier.push(neighbor);
    }
  }
  return distance;
}

MDD::MDD(const std::vector<std::vector<bool>> &free,
         const std::vector<std::vector<int>> &heuristic,
         const Coordinate &start, const Coordinate &goal,
         const std::vector<Constraint> &constraints, int agent,
         int optimal_cost) {
  const int width = static_cast<int>(free.size());
  const int height = free.empty() ? 0 : static_cast<int>(free.front().size());

  const auto constraint_table = ConstraintTable(constraints, goal, agent);

  // Forward pass: generate all reachable cells at each timestep.
  levels_.resize(optimal_cost + 1);
  levels_[0] = {start};

  for (int t = 0; t < optimal_cost; ++t) {
    auto next_locations = std::unordered_set<Coordinate, CoordinateHash>{};
    for (const auto &location : levels_[t]) {
      auto successors = FreeNeighbors(location, width, height, free);
      successors.push_back(location);
      for (const auto &next : successors) {
        const int next_t = t + 1;
        if (heuristic[next.x][next.y] == kUnreachable) continue;
        if (next_t + heuristic[next.x][next.y] > optimal_cost) continue;
        if (constraint_table.IsBlocked(next, next_t)) continue;
        if (constraint_table.IsBlocked(location, next, next_t)) continue;
        next_locations.insert(next);
      }
    }
    levels_[t + 1].assign(next_locations.begin(), next_locations.end());
  }

  // Last level: only the goal can survive.
  auto &last_level = levels_[optimal_cost];
  last_level.erase(
      std::remove_if(last_level.begin(), last_level.end(),
                     [&goal](const Coordinate &c) { return !(c == goal); }),
      last_level.end());

  // Backward pass: prune cells that cannot reach a surviving next level,
  // recording the edges to the cells that survive.
  children_.resize(levels_.size());
  children_.back().assign(levels_.back().size(), {});
  for (int t = optimal_cost - 1; t >= 0; --t) {
    auto surviving = std::unordered_map<Coordinate, int, CoordinateHash>{};
    for (int i = 0; i < static_cast<int>(levels_[t + 1].size()); ++i)
      surviving.emplace(levels_[t + 1][i], i);
    auto pruned = std::vector<Coordinate>{};
    auto pruned_children = std::vector<std::vector<int>>{};
    for (const auto &location : levels_[t]) {
      auto successors = FreeNeighbors(location, width, height, free);
      successors.push_back(location);
      auto children = std::vector<int>{};
      for (const auto &next : successors) {
        const auto it = surviving.find(next);
        if (it != surviving.end() &&
            !constraint_table.IsBlocked(location, next, t + 1))
          children.push_back(it->second);
      }
      if (!children.empty()) {
        pruned.push_back(location);
        pruned_children.push_back(std::move(children));
      }
    }
    levels_[t] = std::move(pruned);
    children_[t] = std::move(pruned_children);
  }
}

int MDD::GetWidth(int timestep) const {
  if (timestep < 0 || timestep >= static_cast<int>(levels_.size())) return 0;
  return static_cast<int>(levels_[timestep].size());
}

bool MDD::IsSingleton(int timestep) const { return GetWidth(timestep) == 1; }

int MDD::GetNumLevels() const { return static_cast<int>(levels_.size()); }

const std::vector<Coordinate> &MDD::GetLevel(int timestep) const {
  return levels_.at(timestep);
}

const std::vector<int> &MDD::GetChildren(int timestep, int index) const {
  return children_.at(timestep).at(index);
}

bool SyncMDDs(const MDD &mdd1, const MDD &mdd2) {
  // `shorter` parks on its goal once it runs out of levels
  const auto &shorter =
      (mdd1.GetNumLevels() <= mdd2.GetNumLevels()) ? mdd1 : mdd2;
  const auto &longer = (&shorter == &mdd1) ? mdd2 : mdd1;
  const int num_short = shorter.GetNumLevels();
  const int num_long = longer.GetNumLevels();
  for (int t = 0; t < num_long; ++t) {
    if (longer.GetWidth(t) == 0 || shorter.GetWidth(std::min(t, num_short - 1)) == 0)
      return false;  // no path at this cost
  }
  if (num_short == 0) return false;

  // coexist[i]: nodes of `longer` that node i of `shorter` can share a
  // timestep with, on some pair of conflict-free paths so far.
  auto coexist = std::vector<std::vector<int>>{{0}};
  for (int t = 1; t < num_long; ++t) {
    const bool parked = (t >= num_short);
    const auto &prev_cells = shorter.GetLevel(std::min(t - 1, num_short - 1));
    const auto &cells = shorter.GetLevel(std::min(t, num_short - 1));
    const auto &prev_others = longer.GetLevel(t - 1);
    const auto &others = longer.GetLevel(t);

    auto next = std::vector<std::vector<int>>(cells.size());
    auto seen = std::vector<std::vector<bool>>(
        cells.size(), std::vector<bool>(others.size(), false));
    bool any = false;
    for (int p = 0; p < static_cast<int>(prev_cells.size()); ++p) {
      static const auto kStay = std::vector<int>{0};
      const auto &children = parked ? kStay : shorter.GetChildren(t - 1, p);
      for (const int i : children) {
        for (const int q : coexist[p]) {
          for (const int j : longer.GetChildren(t - 1, q)) {
            if (cells[i] == others[j]) continue;  // vertex conflict
            if (cells[i] == prev_others[q] && prev_cells[p] == others[j])
              continue;  // edge conflict
            if (seen[i][j]) continue;
            seen[i][j] = true;
            next[i].push_back(j);
            any = true;
          }
        }
      }
    }
    if (!any) return false;
    coexist = std::move(next);
  }
  return true;
}

}  // namespace pllee4::graph
