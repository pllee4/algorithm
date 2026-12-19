/*
 * conflict_avoidance_table.hpp
 *
 * Created on: Dec 10, 2026 22:00
 * Description: Conflict avoidance table (CAT). Records where the other agents
 * are, so the low level can break ties between equally short paths in favour
 * of the one that collides with the fewest of them. It never changes the cost
 * of a path, only which of the optimal paths is returned.
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#pragma once

#include <cstddef>
#include <unordered_map>
#include <vector>

#include "algorithm/robotics/shared_type/constraint.hpp"
#include "algorithm/robotics/shared_type/data_type.hpp"

namespace pllee4::graph {
class ConflictAvoidanceTable {
 public:
  /**
   * @brief Records another agent's path.
   *
   * The agent stays parked on `path.back()` after its last timestep, so it
   * collides with anything that enters that cell later.
   *
   * @param path One cell per timestep.
   */
  void AddPath(const std::vector<Coordinate> &path);

  /**
   * @brief Counts the recorded paths a move collides with.
   *
   * @param from Cell at `t - 1`.
   * @param to Cell at `t`.
   * @param t Arrival timestep.
   * @return Vertex collisions at (`to`, `t`) plus swaps over the edge.
   */
  [[nodiscard]] int NumConflicts(const Coordinate &from, const Coordinate &to,
                                 int t) const;

  /** @brief True if no path has been recorded. */
  [[nodiscard]] bool Empty() const noexcept { return parked_.empty(); }

 private:
  struct EdgeKey {
    Coordinate from;
    Coordinate to;
    int t;
    bool operator==(const EdgeKey &other) const {
      return (from == other.from && to == other.to && t == other.t);
    }
  };

  struct EdgeKeyHash {
    std::size_t operator()(const EdgeKey &k) const noexcept {
      const auto hash = CoordinateHash{};
      return (hash(k.from) * 31 + hash(k.to)) * 31 + std::hash<int>{}(k.t);
    }
  };

  /// Agents in transit, before they park.
  std::unordered_map<State, int, StateHash> vertex_;
  /// Moves `from` -> `to` arriving at `t`.
  std::unordered_map<EdgeKey, int, EdgeKeyHash> edge_;
  /// Arrival timesteps of the agents parked on each cell.
  std::unordered_map<Coordinate, std::vector<int>, CoordinateHash> parked_;
};
}  // namespace pllee4::graph
