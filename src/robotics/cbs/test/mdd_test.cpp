/*
 * mdd_test.cpp
 *
 * Created on: Oct 15, 2026 12:00
 * Description:
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#include "algorithm/robotics/cbs/mdd.hpp"

#include <limits>

#include "gtest/gtest.h"

using namespace pllee4::graph;

namespace {
MDD BuildMDD(int width, int height, const std::vector<Coordinate> &obstacles,
             const Coordinate &start, const Coordinate &goal,
             const std::vector<Constraint> &constraints, int agent,
             int optimal_cost) {
  const auto free = BuildFreeGrid(width, height, obstacles);
  return MDD(free, ComputeHeuristic(free, goal), start, goal, constraints,
             agent, optimal_cost);
}
}  // namespace

// ---- basic structure ----

TEST(MDD, StraightPathAllSingletons) {
  // 5x1 corridor: (0,0) -> (4,0), cost 4.
  // Only one optimal path exists, so every level is a singleton.
  auto mdd = BuildMDD(5, 1, {}, Coordinate{0, 0}, Coordinate{4, 0}, {}, 0, 4);
  EXPECT_EQ(mdd.GetNumLevels(), 5);
  for (int t = 0; t <= 4; ++t) {
    EXPECT_TRUE(mdd.IsSingleton(t)) << "level " << t;
  }
}

TEST(MDD, OpenGridHasMultiplePaths) {
  // 3x3 open grid: (0,0) -> (2,2), cost 4.
  // Multiple optimal paths exist (go right-right-down-down, right-down-right-down, etc.).
  // Middle levels should have width > 1.
  auto mdd = BuildMDD(3, 3, {}, Coordinate{0, 0}, Coordinate{2, 2}, {}, 0, 4);
  EXPECT_EQ(mdd.GetNumLevels(), 5);
  EXPECT_TRUE(mdd.IsSingleton(0));   // start
  EXPECT_TRUE(mdd.IsSingleton(4));   // goal
  EXPECT_GT(mdd.GetWidth(2), 1);     // middle has choices
}

TEST(MDD, StartEqualsGoal) {
  // Cost 0: agent is already at goal. One level, one node.
  auto mdd = BuildMDD(3, 3, {}, Coordinate{1, 1}, Coordinate{1, 1}, {}, 0, 0);
  EXPECT_EQ(mdd.GetNumLevels(), 1);
  EXPECT_TRUE(mdd.IsSingleton(0));
}

TEST(MDD, ObstacleForcesSingleton) {
  // 3x1 corridor with no obstacle: (0,0) -> (2,0), cost 2.
  // Only one path. All singletons.
  auto mdd = BuildMDD(3, 1, {}, Coordinate{0, 0}, Coordinate{2, 0}, {}, 0, 2);
  EXPECT_EQ(mdd.GetNumLevels(), 3);
  EXPECT_TRUE(mdd.IsSingleton(0));
  EXPECT_TRUE(mdd.IsSingleton(1));
  EXPECT_TRUE(mdd.IsSingleton(2));
}

// ---- constraint effects ----

TEST(MDD, VertexConstraintReducesWidth) {
  // 3x2 grid: (0,0) -> (2,0), cost 2.
  // Paths: right-right via (1,0), or down-right-right-up is cost 4 (too long).
  // So only one path. Width at t=1 is 1.
  auto mdd_no_constraint = BuildMDD(3, 2, {}, Coordinate{0, 0}, Coordinate{2, 0}, {}, 0, 2);
  EXPECT_TRUE(mdd_no_constraint.IsSingleton(1));

  // Now block (1,0) at t=1: no path of cost 2 exists.
  auto constraints = std::vector<Constraint>{VertexConstraint{0, Coordinate{1, 0}, 1}};
  auto mdd_constrained = BuildMDD(3, 2, {}, Coordinate{0, 0}, Coordinate{2, 0}, constraints, 0, 2);
  EXPECT_EQ(mdd_constrained.GetWidth(1), 0);
}

// ---- out-of-range access ----

TEST(MDD, OutOfRangeReturnsZeroWidth) {
  auto mdd = BuildMDD(3, 1, {}, Coordinate{0, 0}, Coordinate{2, 0}, {}, 0, 2);
  EXPECT_EQ(mdd.GetWidth(-1), 0);
  EXPECT_EQ(mdd.GetWidth(10), 0);
}

// ---- backward pruning ----

TEST(MDD, BackwardPassPrunesDeadEnds) {
  // 4x4 grid, (0,0) -> (3,3), cost 6 (= Manhattan distance, zero slack).
  // Constraint: agent 0 blocked from (3,2) at t=5.
  //
  // Without the constraint, the forward pass adds (3,1) at t=4 and (3,0)
  // at t=3 because they lie on paths through (3,2) at t=5.
  // With the constraint, (3,2) is absent from level 5, so:
  //   - (3,1) at t=4 has no h-feasible successor → backward pass prunes it
  //   - (3,0) at t=3 only reached t=4 via (3,1) → cascading prune
  //
  // Paths through (2,3) at t=5 survive.

  auto constraints =
      std::vector<Constraint>{VertexConstraint{0, Coordinate{3, 2}, 5}};

  const auto obstacles = std::vector<Coordinate>{Coordinate{1, 1}};
  const auto start = Coordinate{0, 0};
  const auto goal = Coordinate{3, 3};
  auto mdd = BuildMDD(4, 4, obstacles, start, goal, constraints, 0, 6);

  EXPECT_EQ(mdd.GetNumLevels(), 7);

  // Level 4: without backward pruning would have {(3,1),(2,2),(1,3)}.
  // After pruning (3,1), width should be 2.
  EXPECT_EQ(mdd.GetWidth(4), 2);
  const auto &level4 = mdd.GetLevel(4);
  for (const auto &cell : level4) {
    EXPECT_FALSE(cell.x == 3 && cell.y == 1)
        << "(3,1) should be pruned at t=4";
  }

  // Level 3: without backward pruning would have {(3,0),(2,1),(0,3),(1,2)}.
  // After pruning (3,0), width should be 3.
  EXPECT_EQ(mdd.GetWidth(3), 3);
  const auto &level3 = mdd.GetLevel(3);
  for (const auto &cell : level3) {
    EXPECT_FALSE(cell.x == 3 && cell.y == 0)
        << "(3,0) should be pruned at t=3";
  }

  // Level 5: only (2,3) survives.
  EXPECT_EQ(mdd.GetWidth(5), 1);

  // Start and goal are always present.
  EXPECT_TRUE(mdd.IsSingleton(0));
  EXPECT_TRUE(mdd.IsSingleton(6));
}

// ---- cardinality-relevant scenarios ----

TEST(MDD, CrossingAgentsOneCardinal) {
  // 5x5 grid. Agent crosses horizontally: (0,2) -> (4,2), cost 4.
  // At t=2, agent must be at (2,2) — the midpoint. All singletons along the row
  // if h-value pruning eliminates detours.
  auto mdd = BuildMDD(5, 5, {}, Coordinate{0, 2}, Coordinate{4, 2}, {}, 0, 4);
  // Level 2 should be singleton: (2,2) is the only cell at distance 2 from
  // start and distance 2 from goal on a straight line.
  EXPECT_TRUE(mdd.IsSingleton(2));
}

TEST(MDD, WideGridNonSingleton) {
  // 5x5 grid. (0,0) -> (4,4), cost 8.
  // Many optimal paths. Middle levels should be wide.
  auto mdd = BuildMDD(5, 5, {}, Coordinate{0, 0}, Coordinate{4, 4}, {}, 0, 8);
  EXPECT_TRUE(mdd.IsSingleton(0));
  EXPECT_TRUE(mdd.IsSingleton(8));
  EXPECT_GT(mdd.GetWidth(4), 1);
}

// ---- heuristic ----

TEST(MDD, HeuristicIsBfsDistanceAroundObstacles) {
  // 3x2 grid, wall at (1,0). Goal (2,0); (0,0) must detour via row 1.
  const auto free = BuildFreeGrid(3, 2, {Coordinate{1, 0}});
  const auto heuristic = ComputeHeuristic(free, Coordinate{2, 0});
  EXPECT_EQ(heuristic[2][0], 0);
  EXPECT_EQ(heuristic[2][1], 1);
  EXPECT_EQ(heuristic[0][0], 4);
  EXPECT_EQ(heuristic[1][0], std::numeric_limits<int>::max());
}

// ---- edges ----

TEST(MDD, ChildrenFollowTheOnlyPath) {
  auto mdd = BuildMDD(3, 1, {}, Coordinate{0, 0}, Coordinate{2, 0}, {}, 0, 2);
  ASSERT_EQ(mdd.GetNumLevels(), 3);
  EXPECT_EQ(mdd.GetChildren(0, 0), std::vector<int>{0});
  EXPECT_EQ(mdd.GetChildren(1, 0), std::vector<int>{0});
  EXPECT_TRUE(mdd.GetChildren(2, 0).empty());
}

TEST(MDD, ChildrenIncludeWaitWhenSlack) {
  // cost 2 for a 1-step move: wait-then-move or move-then-wait
  auto mdd = BuildMDD(2, 1, {}, Coordinate{0, 0}, Coordinate{1, 0}, {}, 0, 2);
  ASSERT_EQ(mdd.GetWidth(1), 2);
  EXPECT_EQ(mdd.GetChildren(0, 0).size(), 2);
}

// ---- SyncMDDs ----

TEST(SyncMDDs, CrossingAtCenterIsDependent) {
  // 3x3, both forced through (1,1) at t=1 by a straight cost-2 route.
  auto mdd1 = BuildMDD(3, 3, {Coordinate{0, 0}, Coordinate{2, 0},
                              Coordinate{0, 2}, Coordinate{2, 2}},
                       Coordinate{0, 1}, Coordinate{2, 1}, {}, 0, 2);
  auto mdd2 = BuildMDD(3, 3, {Coordinate{0, 0}, Coordinate{2, 0},
                              Coordinate{0, 2}, Coordinate{2, 2}},
                       Coordinate{1, 0}, Coordinate{1, 2}, {}, 1, 2);
  EXPECT_FALSE(SyncMDDs(mdd1, mdd2));
}

TEST(SyncMDDs, ParallelRowsAreIndependent) {
  auto mdd1 = BuildMDD(3, 2, {}, Coordinate{0, 0}, Coordinate{2, 0}, {}, 0, 2);
  auto mdd2 = BuildMDD(3, 2, {}, Coordinate{0, 1}, Coordinate{2, 1}, {}, 1, 2);
  EXPECT_TRUE(SyncMDDs(mdd1, mdd2));
}

TEST(SyncMDDs, HeadOnSwapIsDependent) {
  auto mdd1 = BuildMDD(2, 1, {}, Coordinate{0, 0}, Coordinate{1, 0}, {}, 0, 1);
  auto mdd2 = BuildMDD(2, 1, {}, Coordinate{1, 0}, Coordinate{0, 0}, {}, 1, 1);
  EXPECT_FALSE(SyncMDDs(mdd1, mdd2));
}

TEST(SyncMDDs, NonCardinalButStillIndependent) {
  // 3x3 open grid, both agents have several optimal paths and can dodge.
  auto mdd1 = BuildMDD(3, 3, {}, Coordinate{0, 0}, Coordinate{2, 2}, {}, 0, 4);
  auto mdd2 = BuildMDD(3, 3, {}, Coordinate{2, 0}, Coordinate{0, 2}, {}, 1, 4);
  EXPECT_TRUE(SyncMDDs(mdd1, mdd2));
}

TEST(SyncMDDs, ParkedAgentBlocksTheOther) {
  // 3x1 corridor. Agent 1 parks on (1,0) at t=0; agent 0 must cross it.
  auto mdd1 = BuildMDD(3, 1, {}, Coordinate{0, 0}, Coordinate{2, 0}, {}, 0, 2);
  auto mdd2 = BuildMDD(3, 1, {}, Coordinate{1, 0}, Coordinate{1, 0}, {}, 1, 0);
  EXPECT_FALSE(SyncMDDs(mdd1, mdd2));
  EXPECT_FALSE(SyncMDDs(mdd2, mdd1));
}

TEST(SyncMDDs, EmptyMDDIsDependent) {
  // cost 1 is too short to cross a 3-cell corridor
  auto mdd1 = BuildMDD(3, 1, {}, Coordinate{0, 0}, Coordinate{2, 0}, {}, 0, 1);
  auto mdd2 = BuildMDD(3, 2, {}, Coordinate{0, 1}, Coordinate{1, 1}, {}, 1, 1);
  EXPECT_FALSE(SyncMDDs(mdd1, mdd2));
}

TEST(SyncMDDs, NonSingletonButDependent) {
  // 5x1 corridor. Agent 1 parks on (2,0). Agent 0 crosses it with one wait
  // of slack, so its MDD is wide around the conflict, yet every path of
  // either cost collides: dependent although not cardinal.
  auto mdd1 = BuildMDD(5, 1, {}, Coordinate{0, 0}, Coordinate{4, 0}, {}, 0, 5);
  auto mdd2 = BuildMDD(5, 1, {}, Coordinate{2, 0}, Coordinate{2, 0}, {}, 1, 0);
  ASSERT_GT(mdd1.GetWidth(2), 1);
  EXPECT_FALSE(SyncMDDs(mdd1, mdd2));
}

TEST(SyncMDDs, WaitingForTheOtherToLeaveIsIndependent) {
  // 3x2 grid. Agent 1 starts on (1,0), in agent 0's row, and steps down to
  // (1,1). Agent 0 can wait at (0,0) and cross after it has left.
  auto mdd1 = BuildMDD(3, 2, {}, Coordinate{0, 0}, Coordinate{2, 0}, {}, 0, 3);
  auto mdd2 = BuildMDD(3, 2, {}, Coordinate{1, 0}, Coordinate{1, 1}, {}, 1, 1);
  EXPECT_TRUE(SyncMDDs(mdd1, mdd2));
}
