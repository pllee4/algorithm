/*
 * corridor_reasoning.hpp
 *
 * Created on: Dec 10, 2026 23:30
 * Description: Corridor symmetry reasoning for CBS (Li et al., AAAI 2020),
 * the GC strategy of CBSH2-RTC. Two agents crossing a corridor (a chain of
 * cells with exactly two free neighbours) in opposite directions collide
 * cell after cell: a vertex split only pushes the conflict one cell along,
 * costing one CT level per cell. Instead each child bans one agent from the
 * corridor's far end for the whole time the other needs to get through
 * (a RANGE constraint), resolving every one of those conflicts at once.
 *
 * GC combines two variants:
 *  - STC: agents may also start or end inside the corridor; an agent whose
 *    goal is inside gets length constraints (a corridor-target split).
 *  - PC: a single edge both agents are forced through head-on is treated
 *    as a corridor of length 1 (pseudo-corridor).
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#pragma once

#include <functional>
#include <optional>
#include <utility>
#include <vector>

#include "algorithm/robotics/cbs/conflict.hpp"
#include "algorithm/robotics/shared_type/constraint.hpp"
#include "algorithm/robotics/shared_type/constraint_table.hpp"
#include "algorithm/robotics/shared_type/data_type.hpp"

namespace pllee4::graph {

/**
 * @brief Earliest arrival at `end`, ignoring goals and holding times.
 *
 * Space-time A* from `start` at t=0 under `table`, used to compare going
 * through a corridor against detouring around it.
 *
 * @param free Free-cell grid indexed as free[x][y].
 * @param start Cell at t=0.
 * @param end Cell to reach.
 * @param table Constraints of the agent.
 * @param blocked_edge If set, an edge blocked in both directions forever.
 * @param upper_bound Arrivals at or after this are not searched for.
 * @return The arrival time, or ConstraintTable::kMaxTimestep if none.
 */
[[nodiscard]] int GetTravelTime(
    const std::vector<std::vector<bool>> &free, const Coordinate &start,
    const Coordinate &end, const ConstraintTable &table,
    const std::optional<std::pair<Coordinate, Coordinate>> &blocked_edge,
    int upper_bound);

class CorridorReasoning {
 public:
  /// True if the agent's MDD is a single cell at the timestep.
  using IsSingleton = std::function<bool(int agent, int timestep)>;

  /** @param free Free-cell grid indexed as free[x][y]; must outlive this. */
  explicit CorridorReasoning(const std::vector<std::vector<bool>> &free)
      : free_(free) {}

  /**
   * @brief Upgrades a vertex, edge or target conflict to a corridor
   * conflict, if it is one.
   *
   * @param conflict The conflict between two agents.
   * @param solution Current paths; each ends on its agent's goal.
   * @param constraints All constraints at the CT node.
   * @param is_singleton MDD query for the pseudo-corridor test.
   * @return The corridor conflict, or std::nullopt.
   */
  [[nodiscard]] std::optional<Conflict> Run(
      const Conflict &conflict, const Solution &solution,
      const std::vector<Constraint> &constraints,
      const IsSingleton &is_singleton) const;

  /** @brief Number of free 4-connected neighbours of a cell. */
  [[nodiscard]] int GetDegree(const Coordinate &cell) const;

  /**
   * @brief The corridor through the conflict, if one of its cells has
   * degree 2.
   *
   * @return [endpoint, corridor cells..., endpoint], empty if none.
   */
  [[nodiscard]] std::vector<Coordinate> FindCorridor(
      const Coordinate &loc1, const std::optional<Coordinate> &loc2) const;

 private:
  /// Where a conflict happens, read from its first child's constraint.
  struct Location {
    Coordinate loc1;
    std::optional<Coordinate> loc2;  ///< Set for an edge conflict.
    int timestep;
  };

  [[nodiscard]] static std::optional<Location> GetLocation(
      const Conflict &conflict);

  [[nodiscard]] std::vector<Coordinate> GetNeighbours(
      const Coordinate &cell) const;

  [[nodiscard]] int TravelTime(
      const Path &path, int agent, const Coordinate &end,
      const std::vector<Constraint> &constraints,
      const std::optional<std::pair<Coordinate, Coordinate>> &blocked_edge,
      int upper_bound) const;

  /// STC: corridor and corridor-target conflicts.
  [[nodiscard]] std::optional<Conflict> FindCorridorTargetConflict(
      const Conflict &conflict, const Location &where,
      const Solution &solution,
      const std::vector<Constraint> &constraints) const;

  /// PC: a single edge as a corridor of length 1.
  [[nodiscard]] std::optional<Conflict> FindPseudoCorridorConflict(
      const Conflict &conflict, const Location &where,
      const Solution &solution, const std::vector<Constraint> &constraints,
      const IsSingleton &is_singleton) const;

  /**
   * @brief How long each agent can be kept off its far endpoint.
   *
   * Each bound is the shorter of the agent's own detour around the corridor
   * and the time the other agent needs to clear it.
   *
   * @return The two range ends, or std::nullopt if a range would not block
   * the agent's current path.
   */
  [[nodiscard]] std::optional<std::pair<int, int>> GetTimeRanges(
      const Solution &solution, const std::vector<Constraint> &constraints,
      int a1, int a2, const Coordinate &endpoint1, const Coordinate &endpoint2,
      const Coordinate &from1, const Coordinate &from2, int lowerbound1,
      int lowerbound2, int corridor_length) const;

  const std::vector<std::vector<bool>> &free_;
};

}  // namespace pllee4::graph
