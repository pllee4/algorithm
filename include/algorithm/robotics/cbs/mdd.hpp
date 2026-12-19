/*
 * mdd.hpp
 *
 * Created on: Oct 15, 2026 21:00
 * Description: Multi-Valued Decision Diagram (MDD). A layered DAG of all
 * optimal-cost paths for one agent under a set of constraints. Level t
 * contains every cell the agent could occupy at timestep t in some
 * optimal path. Width 1 at a level means the agent is forced through
 * that cell (singleton), which is the basis for cardinality classification
 * in CBS: both singletons → cardinal, one → semi, neither → non.
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#pragma once

#include <vector>

#include "algorithm/robotics/shared_type/constraint.hpp"
#include "algorithm/robotics/shared_type/data_type.hpp"

namespace pllee4::graph {

/**
 * @brief Builds the free-cell grid indexed as free[x][y].
 *
 * @param width Grid columns.
 * @param height Grid rows.
 * @param obstacles Blocked cells.
 */
[[nodiscard]] std::vector<std::vector<bool>> BuildFreeGrid(
    int width, int height, const std::vector<Coordinate> &obstacles);

/**
 * @brief BFS distance from every cell to `goal`, indexed as distance[x][y].
 *
 * Depends only on the static map and the goal, so it is computed once per
 * agent and reused by every MDD (as CBSH2-RTC's my_heuristic). Unreachable
 * cells hold std::numeric_limits<int>::max().
 *
 * @param free Free-cell grid indexed as free[x][y], see BuildFreeGrid.
 * @param goal Agent's goal cell.
 */
[[nodiscard]] std::vector<std::vector<int>> ComputeHeuristic(
    const std::vector<std::vector<bool>> &free, const Coordinate &goal);

class MDD {
 public:
  /**
   * @brief Builds the MDD for one agent.
   *
   * Forward pass: starting from `start` at t=0, generates all reachable
   * cells at each timestep where t + h(cell) <= optimal_cost, pruning by
   * constraints. Only the goal survives at the last level.
   *
   * Backward pass: removes cells that have no valid transition to a
   * surviving cell at the next level.
   *
   * @param free Free-cell grid indexed as free[x][y], see BuildFreeGrid.
   * @param heuristic Distance to `goal`, see ComputeHeuristic.
   * @param start Agent's start cell.
   * @param goal Agent's goal cell.
   * @param constraints All constraints from root to this CT node.
   * @param agent Agent index (for ConstraintTable dual behaviour).
   * @param optimal_cost The agent's current path cost (path.size() - 1).
   */
  MDD(const std::vector<std::vector<bool>> &free,
      const std::vector<std::vector<int>> &heuristic, const Coordinate &start,
      const Coordinate &goal, const std::vector<Constraint> &constraints,
      int agent, int optimal_cost);

  /** @brief Number of cells at this timestep in the MDD. */
  [[nodiscard]] int GetWidth(int timestep) const;

  /** @brief True if there is exactly one cell at this timestep. */
  [[nodiscard]] bool IsSingleton(int timestep) const;

  /** @brief Number of levels (optimal_cost + 1). */
  [[nodiscard]] int GetNumLevels() const;

  /** @brief Cells at the given timestep. */
  [[nodiscard]] const std::vector<Coordinate> &GetLevel(int timestep) const;

  /**
   * @brief Edges out of one cell of the MDD.
   *
   * @param timestep Level of the cell, below the last level.
   * @param index Position of the cell in GetLevel(timestep).
   * @return Positions in GetLevel(timestep + 1) the cell can move to.
   */
  [[nodiscard]] const std::vector<int> &GetChildren(int timestep,
                                                    int index) const;

 private:
  std::vector<std::vector<Coordinate>> levels_;
  /// children_[t][i]: edges from levels_[t][i] into levels_[t + 1].
  std::vector<std::vector<std::vector<int>>> children_;
};

/**
 * @brief Checks whether two agents can both keep their MDD's cost.
 *
 * Merges the two MDDs level by level (as CBSH2-RTC's SyncMDDs), keeping for
 * each cell of one the cells of the other it can coexist with without a
 * vertex or edge conflict. The agent with the shorter MDD parks on its goal
 * afterwards. If a whole level empties, every pair of optimal paths
 * collides and the agents are dependent: this is the DG heuristic's edge.
 *
 * @return true if a conflict-free pair of optimal paths exists.
 */
[[nodiscard]] bool SyncMDDs(const MDD &mdd1, const MDD &mdd2);

}  // namespace pllee4::graph
