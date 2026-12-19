/*
 * cbs.hpp
 *
 * Created on: Oct 04, 2026 10:00
 * Description: Conflict-Based Search (CBS) — the high-level solver. Builds
 * a constraint tree: each node stores only the delta from its parent
 * (new constraints and replanned paths). The full solution and constraint
 * set are reconstructed by walking the parent chain to the root.
 *
 * Key design choices matching CBSH2-RTC:
 *  - Delta storage: each CT node holds only new constraints and replanned
 *    paths, not a full copy. Memory scales with tree depth, not breadth.
 *  - Conflict selection: priority (cardinal > semi > non) then type
 *    (mutex > target > corridor > rectangle > standard).
 *  - LEQLENGTH child triggers a replanning cascade: every agent whose
 *    path crosses the blocked cell at or after t is replanned.
 *  - GLENGTH child replans only the named agent.
 *  - OPEN is ordered by f = g + h, with an admissible heuristic (CG, DG or
 *    WDG) computed lazily: a node's first pop only classifies its conflicts
 *    and computes h, then pushes it back.
 *  - Conflicts are detected incrementally: a child inherits its parent's
 *    conflicts that do not involve a replanned agent.
 *  - Bypass: a child that costs the same as its parent but has fewer
 *    conflicting pairs hands its paths to the parent instead of branching.
 *  - MDDs and pairwise heuristic edges are cached by the constraints they
 *    depend on, so CT nodes anywhere in the tree share them.
 *  - Symmetry reasoning upgrades a conflict before branching: corridor,
 *    then target, then rectangle, then plain vertex / edge.
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#pragma once

#include <array>
#include <chrono>
#include <cstddef>
#include <limits>
#include <memory>
#include <unordered_map>
#include <utility>
#include <vector>

#include "algorithm/robotics/astar/space_time_astar.hpp"
#include "algorithm/robotics/cbs/conflict.hpp"
#include "algorithm/robotics/cbs/mdd.hpp"
#include "algorithm/robotics/shared_type/constraint.hpp"
#include "algorithm/robotics/shared_type/data_type.hpp"

namespace pllee4::graph {

struct Agent {
  Coordinate start;
  Coordinate goal;
};

/// Admissible high-level heuristic, see cbs_heuristic.hpp.
enum class HeuristicType {
  kZero,  ///< None: OPEN is ordered by g, as plain CBS.
  kCG,    ///< Cardinal conflict graph, vertex cover.
  kDG,    ///< Pairwise dependency graph from merged MDDs, vertex cover.
  kWDG,   ///< Weighted dependency graph from 2-agent CBS, weighted cover.
};

struct CBSOptions {
  HeuristicType heuristic{HeuristicType::kWDG};
  /// Classify conflicts as cardinal / semi / non with MDDs (ICBS). CG, DG
  /// and WDG all rely on it.
  bool prioritize_conflicts{true};
  /// Adopt a child's paths when it costs no more and has fewer conflicts.
  bool bypass{true};
  /// Split corridor conflicts with range constraints (GC), see
  /// corridor_reasoning.hpp.
  bool corridor_reasoning{true};
  /// Split rectangle conflicts with barrier constraints (RM), see
  /// rectangle_reasoning.hpp.
  bool rectangle_reasoning{true};
  /// Give up after expanding this many CT nodes.
  int node_limit{std::numeric_limits<int>::max()};
};

/**
 * @brief CBS high-level search.
 *
 * Construct with the grid dimensions, obstacles and agents; then call
 * Solve(). The result contains the optimal (minimum sum-of-costs)
 * conflict-free solution if one exists within the time limit.
 */
class CBS {
 public:
  /// Result::lower_bound when the instance has been proven unsolvable.
  static constexpr int kUnsolvable = std::numeric_limits<int>::max();

  struct Result {
    Solution solution;
    int cost{};
    int makespan{};
    int expanded{};
    int generated{};
    bool solved{false};
    /// Proven lower bound on the optimal cost: the cost itself if solved,
    /// kUnsolvable if no solution exists.
    int lower_bound{};
  };

  CBS(int width, int height, const std::vector<Coordinate> &obstacles,
      const std::vector<Agent> &agents, CBSOptions options = {});

  Result Solve(int time_limit_ms = 60000);

 private:
  using Clock = std::chrono::steady_clock;

  /// Canonical, sorted encoding of a set of constraints, used as a cache key.
  using ConstraintKey = std::vector<std::array<int, 7>>;

  struct ConstraintKeyHash {
    std::size_t operator()(const ConstraintKey &key) const noexcept;
  };

  struct CTNode {
    std::shared_ptr<CTNode> parent;
    std::vector<Constraint> new_constraints;
    std::vector<std::pair<int, Path>> new_paths;
    /// Classified conflicts, at most one per agent pair.
    std::vector<std::shared_ptr<const Conflict>> conflicts;
    /// Conflicts found since the last classification.
    std::vector<std::shared_ptr<const Conflict>> unknown;
    /// DG / WDG edge weights, keyed by a1 * num_agents + a2 with a1 < a2.
    std::unordered_map<int, int> conflict_graph;
    int g{};
    int h{};
    int depth{};
    /// Conflicting agent pairs: among equal f, fewer is closer to a solution.
    int tie_breaking{};
    bool h_computed{false};
  };

  /**
   * @brief Two-agent sub-problem of `parent`, solved for a WDG edge.
   *
   * Shares the parent's map, heuristics and planners.
   *
   * @param constraints Constraints on the pair, renumbered to 0 and 1.
   * @param paths The pair's current paths, used as the root solution.
   */
  CBS(const CBS &parent, int a1, int a2, std::vector<Constraint> constraints,
      Solution paths, CBSOptions options);

  /**
   * @brief Runs the search.
   *
   * @param deadline When to give up.
   * @param lower_bound A lower bound on the optimal cost already known.
   */
  Result Solve(Clock::time_point deadline, int lower_bound);

  /** @brief Replans one agent, breaking ties away from the others. */
  Path PlanAgent(int agent, const std::vector<Constraint> &constraints,
                 const Solution &solution);

  Solution GetSolution(const CTNode &node) const;

  std::vector<Constraint> GetAllConstraints(const CTNode &node) const;

  /**
   * @brief Builds the child for one side of a split.
   * @return nullptr if a replanned agent has no path.
   */
  std::shared_ptr<CTNode> GenerateChild(
      const std::shared_ptr<CTNode> &parent, const Solution &parent_solution,
      const std::vector<Constraint> &new_constraints);

  std::vector<int> AgentsToReplan(
      const Solution &parent_solution,
      const std::vector<Constraint> &new_constraints) const;

  /**
   * @brief Finds the node's conflicts: those of its parent not involving a
   * replanned agent, plus a fresh scan of every pair that does.
   */
  void FindConflicts(CTNode &node, const Solution &solution,
                     const std::vector<int> &replanned) const;

  /** @brief Classifies `unknown` into `conflicts`, one per agent pair. */
  void ClassifyConflicts(CTNode &node, const Solution &solution,
                         const std::vector<Constraint> &constraints);

  std::shared_ptr<const Conflict> ChooseConflict(const CTNode &node) const;

  /**
   * @brief Computes the admissible heuristic of a node on its first pop.
   * @return false if the node cannot lead to a solution and is pruned.
   */
  bool ComputeInformedHeuristic(CTNode &node, const Solution &solution,
                        const std::vector<Constraint> &constraints,
                        Clock::time_point deadline);

  /** @brief The agent's MDD at `cost`, from the cache when possible. */
  const MDD &GetMDD(int agent, const std::vector<Constraint> &constraints,
                    int cost);

  /** @brief True if the two agents cannot both keep their current cost. */
  bool Dependent(int a1, int a2, const Solution &solution,
                 const std::vector<Constraint> &constraints);

  /**
   * @brief WDG edge weight: extra cost the pair needs to stop colliding.
   * @return kUnsolvable if the pair has no solution.
   */
  int Solve2Agents(int a1, int a2, const Solution &solution,
                   const std::vector<Constraint> &constraints, bool dependent,
                   Clock::time_point deadline);

  /** @brief Cache key for whatever depends on the agent's constraints. */
  static ConstraintKey MakeKey(const std::vector<Constraint> &constraints,
                               int agent, int cost);

  CBSOptions options_;
  std::shared_ptr<const std::vector<std::vector<bool>>> free_;
  std::vector<Agent> agents_;
  std::vector<std::shared_ptr<SpaceTimeAstar>> planners_;
  std::vector<std::shared_ptr<const std::vector<std::vector<int>>>>
      heuristics_;
  /// Root constraints and paths; empty except in a sub-problem.
  std::vector<Constraint> initial_constraints_;
  Solution initial_paths_;

  std::vector<std::unordered_map<ConstraintKey, MDD, ConstraintKeyHash>>
      mdd_cache_;
  std::unordered_map<ConstraintKey, int, ConstraintKeyHash> pair_cache_;
};

}  // namespace pllee4::graph
