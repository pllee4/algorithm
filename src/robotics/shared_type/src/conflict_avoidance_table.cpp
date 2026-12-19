/*
 * conflict_avoidance_table.cpp
 *
 * Created on: Dec 10, 2026 22:00
 * Description: Implementation of the conflict avoidance table, see
 * conflict_avoidance_table.hpp.
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#include "algorithm/robotics/shared_type/conflict_avoidance_table.hpp"

namespace pllee4::graph {

void ConflictAvoidanceTable::AddPath(const std::vector<Coordinate> &path) {
  if (path.empty()) return;
  const auto last = static_cast<int>(path.size()) - 1;
  for (int t = 0; t < last; ++t) {
    ++vertex_[State{path[t], t}];
    ++edge_[EdgeKey{path[t], path[t + 1], t + 1}];
  }
  parked_[path.back()].push_back(last);
}

int ConflictAvoidanceTable::NumConflicts(const Coordinate &from,
                                         const Coordinate &to, int t) const {
  int count = 0;
  if (const auto it = vertex_.find(State{to, t}); it != vertex_.end())
    count += it->second;
  if (const auto it = parked_.find(to); it != parked_.end()) {
    for (const auto arrival : it->second) {
      if (arrival <= t) ++count;
    }
  }
  // a swap: the other agent moves to -> from over the same timestep
  if (!(from == to)) {
    if (const auto it = edge_.find(EdgeKey{to, from, t}); it != edge_.end())
      count += it->second;
  }
  return count;
}

}  // namespace pllee4::graph
