/*
 * cbs_test.cpp
 *
 * Created on: Oct 04, 2026 10:00
 * Description:
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#include "algorithm/robotics/cbs/cbs.hpp"

#include "gtest/gtest.h"

using namespace pllee4::graph;

// ---- helpers ----

namespace {
void ExpectOptimal(const CBS::Result& r, int expected_soc) {
  ASSERT_TRUE(r.solved);
  EXPECT_EQ(r.cost, expected_soc);
  EXPECT_TRUE(IsConflictFree(r.solution));
}
}  // namespace

// ---- single agent ----

TEST(CBS, SingleAgent) {
  const auto r = CBS(3, 1, {}, {{Coordinate{0, 0}, Coordinate{2, 0}}}).Solve();
  ExpectOptimal(r, 2);
  EXPECT_EQ(r.makespan, 2);
}

// ---- two agents, no conflict ----

TEST(CBS, DisjointPaths) {
  CBS cbs(3, 3, {},
          {{Coordinate{0, 0}, Coordinate{2, 0}},
           {Coordinate{0, 2}, Coordinate{2, 2}}});
  const auto r = cbs.Solve();
  ExpectOptimal(r, 4);
}

// ---- two agents, head-on swap ----

TEST(CBS, HeadOnSwap) {
  // 3x2 grid. Agents must swap ends of row y=0. Every same-row path
  // hits a vertex or edge conflict, so one agent must detour through
  // row y=1 (cost +2). SOC = 2 + 4 = 6.
  CBS cbs(3, 2, {},
          {{Coordinate{0, 0}, Coordinate{2, 0}},
           {Coordinate{2, 0}, Coordinate{0, 0}}});
  const auto r = cbs.Solve();
  ExpectOptimal(r, 6);
}

// ---- target conflict ----

TEST(CBS, TargetConflict) {
  // 3x2 grid.
  // Agent 0: (0,0) -> (1,0)  parks at t=1.
  // Agent 1: (2,0) -> (0,0)  direct path crosses (1,0) at t=1.
  // SOC = 5: agent 0 cost 1 (direct), agent 1 detours through y=1
  // to avoid the parked cell: (2,0)->(2,1)->(1,1)->(0,1)->(0,0) = 4.
  CBS cbs(3, 2, {},
          {{Coordinate{0, 0}, Coordinate{1, 0}},
           {Coordinate{2, 0}, Coordinate{0, 0}}});
  const auto r = cbs.Solve();
  ExpectOptimal(r, 5);
}

// ---- three agents ----

TEST(CBS, ThreeAgentsOneDisjoint) {
  // 3x3 grid. Agents 0 and 1 swap on row y=0 (SOC 6), agent 2 is
  // independent on row y=2 (cost 2). Total SOC = 8.
  CBS cbs(3, 3, {},
          {{Coordinate{0, 0}, Coordinate{2, 0}},
           {Coordinate{2, 0}, Coordinate{0, 0}},
           {Coordinate{0, 2}, Coordinate{2, 2}}});
  const auto r = cbs.Solve();
  ExpectOptimal(r, 8);
}

// ---- obstacles ----

TEST(CBS, ObstacleForcesDetour) {
  // 3x2 grid with obstacle at (1,0).
  // Shortest: (0,0)->(0,1)->(1,1)->(2,1)->(2,0), cost 4.
  CBS cbs(3, 2, {Coordinate{1, 0}}, {{Coordinate{0, 0}, Coordinate{2, 0}}});
  const auto r = cbs.Solve();
  ExpectOptimal(r, 4);
}

// ---- unsolvable ----

TEST(CBS, UnsolvableReturnsNotSolved) {
  CBS cbs(3, 1, {Coordinate{1, 0}}, {{Coordinate{0, 0}, Coordinate{2, 0}}});
  const auto r = cbs.Solve();
  EXPECT_FALSE(r.solved);
}

// ---- infeasible replan (target conflict on tiny grid) ----

TEST(CBS, InfeasibleReplanOnTinyGrid) {
  // 2x1 grid. Agent 0: (0,0) -> (1,0). Agent 1: (1,0) -> (1,0) (trivial).
  // Target conflict at t=1: both parked at (1,0), agent 1 shorter.
  // LeqLength child blocks (1,0) for agent 0 from t=1 -> infeasible replan.
  // GLength child forces agent 1 to bounce, creating perpetual swap conflicts
  // on this 2-cell grid (unsolvable).
  CBS cbs(2, 1, {},
          {{Coordinate{0, 0}, Coordinate{1, 0}},
           {Coordinate{1, 0}, Coordinate{1, 0}}});
  const auto r = cbs.Solve(200);
  EXPECT_FALSE(r.solved);
}

// ---- short-path parked agent in AgentsToReplan ----

TEST(CBS, ShortPathParkedAgentInReplan) {
  // 3x2 grid. Three agents sharing goal (2,0):
  //   Agent 0: (2,0) → (2,0)  trivial, cost 0.
  //   Agent 1: (1,0) → (2,0)  cost 1.
  //   Agent 2: (2,1) → (2,0)  cost 1.
  // At root, target conflict between agent 0 (shortest) and another at t=1.
  // GLength child: agent 0 replanned with cost >= 2.
  // At depth 2: target conflict at t=2 generates LeqLength{x, (2,0), 2}.
  // The OTHER cost-1 agent has path.size()-1 = 1 < leq->t = 2 and is parked
  // at (2,0), triggering the short-path branch in AgentsToReplan.
  // Problem is unsolvable (3 agents cannot all park at one cell).
  CBS cbs(3, 2, {},
          {{Coordinate{2, 0}, Coordinate{2, 0}},
           {Coordinate{1, 0}, Coordinate{2, 0}},
           {Coordinate{2, 1}, Coordinate{2, 0}}});
  const auto r = cbs.Solve(500);
  EXPECT_FALSE(r.solved);
}

// ---- result statistics ----

TEST(CBS, DisjointPathsExpandOneNode) {
  CBS cbs(3, 3, {},
          {{Coordinate{0, 0}, Coordinate{2, 0}},
           {Coordinate{0, 2}, Coordinate{2, 2}}});
  const auto r = cbs.Solve();
  ASSERT_TRUE(r.solved);
  EXPECT_EQ(r.expanded, 1);
  EXPECT_EQ(r.generated, 1);
}

// ---- bottleneck ----

TEST(CBS, BottleneckRequiresWaiting) {
  // 3x3 grid with obstacles at (1,0) and (1,2).
  //   . X .
  //   . . .
  //   . X .
  // Both agents must pass through the bottleneck (0,1)->(1,1)->(2,1).
  // One must wait: SOC = 4 + 5 = 9.
  CBS cbs(3, 3, {Coordinate{1, 0}, Coordinate{1, 2}},
          {{Coordinate{0, 0}, Coordinate{2, 0}},
           {Coordinate{0, 2}, Coordinate{2, 2}}});
  const auto r = cbs.Solve();
  ExpectOptimal(r, 9);
}

// ---- non-cardinal conflict ----

TEST(CBS, NonCardinalConflictOnWideGrid) {
  // 5x5 open grid. Two agents with many optimal paths.
  // Agent 0: (0,0) -> (2,2), cost 4. Multiple paths exist.
  // Agent 1: (2,0) -> (0,2), cost 4. Multiple paths exist.
  // The conflict at the center is non-cardinal because both MDDs
  // have width > 1 at the conflict timestep.
  CBS cbs(5, 5, {},
          {{Coordinate{0, 0}, Coordinate{2, 2}},
           {Coordinate{2, 0}, Coordinate{0, 2}}});
  const auto r = cbs.Solve();
  ASSERT_TRUE(r.solved);
  EXPECT_TRUE(IsConflictFree(r.solution));
}

// ---- crossing agents ----

TEST(CBS, CrossingAgents) {
  // 5x5 grid. Two agents cross at the center.
  // Agent 0: (0,2) -> (4,2) cost 4.
  // Agent 1: (2,0) -> (2,4) cost 4.
  // They conflict at (2,2) at t=2. One waits, SOC = 4 + 5 = 9.
  CBS cbs(5, 5, {},
          {{Coordinate{0, 2}, Coordinate{4, 2}},
           {Coordinate{2, 0}, Coordinate{2, 4}}});
  const auto r = cbs.Solve();
  ASSERT_TRUE(r.solved);
  EXPECT_TRUE(IsConflictFree(r.solution));
  EXPECT_GE(r.cost, 9);
}

// ---- options: every configuration stays optimal ----

namespace {
struct Case {
  int width;
  int height;
  std::vector<Coordinate> obstacles;
  std::vector<Agent> agents;
  int soc;
};

/// 7x3 corridor: row y=1 is the only way between the two side columns.
std::vector<Coordinate> CorridorObstacles() {
  auto obstacles = std::vector<Coordinate>{};
  for (int x = 1; x <= 5; ++x) {
    obstacles.push_back(Coordinate{x, 0});
    obstacles.push_back(Coordinate{x, 2});
  }
  return obstacles;
}

std::vector<CBSOptions> AllOptions() {
  auto all = std::vector<CBSOptions>{};
  for (auto h : {HeuristicType::kZero, HeuristicType::kCG, HeuristicType::kDG,
                 HeuristicType::kWDG}) {
    for (int flags = 0; flags < 8; ++flags) {
      auto options = CBSOptions{};
      options.heuristic = h;
      options.bypass = (flags & 1) != 0;
      options.corridor_reasoning = (flags & 2) != 0;
      options.rectangle_reasoning = (flags & 4) != 0;
      all.push_back(options);
    }
  }
  return all;
}
}  // namespace

TEST(CBS, EveryOptionFindsTheOptimalCost) {
  // Expected costs cross-checked against CBSH2-RTC.
  const auto cases = std::vector<Case>{
      {3, 2, {}, {{{0, 0}, {2, 0}}, {{2, 0}, {0, 0}}}, 6},
      {3, 2, {}, {{{0, 0}, {1, 0}}, {{2, 0}, {0, 0}}}, 5},
      {3, 3, {{1, 0}, {1, 2}}, {{{0, 0}, {2, 0}}, {{0, 2}, {2, 2}}}, 9},
      {7, 3, CorridorObstacles(), {{{0, 0}, {6, 2}}, {{6, 0}, {0, 2}}}, 23},
      {8, 8, {}, {{{6, 1}, {1, 7}}, {{7, 2}, {0, 5}}}, 22},
  };
  for (const auto &options : AllOptions()) {
    for (const auto &c : cases) {
      const auto r = CBS(c.width, c.height, c.obstacles, c.agents, options)
                         .Solve(5000);
      ExpectOptimal(r, c.soc);
      EXPECT_EQ(r.lower_bound, c.soc);
    }
  }
}

// ---- symmetry reasoning ----

TEST(CBS, CorridorReasoningResolvesTheSwapAtOnce) {
  // Two agents swap sides through a 5-cell corridor; one must wait outside.
  // Vertex splits push the conflict one cell at a time, a range split
  // decides who goes first in one step.
  const auto agents = std::vector<Agent>{{{0, 0}, {6, 2}}, {{6, 0}, {0, 2}}};
  auto without = CBSOptions{};
  without.corridor_reasoning = false;
  const auto plain = CBS(7, 3, CorridorObstacles(), agents, without).Solve();
  const auto corridor = CBS(7, 3, CorridorObstacles(), agents).Solve();
  ExpectOptimal(plain, 23);
  ExpectOptimal(corridor, 23);
  EXPECT_LT(corridor.expanded, plain.expanded);
}

TEST(CBS, RectangleReasoningResolvesTheCrossingAtOnce) {
  // Two agents cross an empty 8x8 grid diagonally in the same direction:
  // every pair of shortest paths collides inside the shared rectangle.
  const auto agents = std::vector<Agent>{{{6, 1}, {1, 7}}, {{7, 2}, {0, 5}}};
  auto without = CBSOptions{};
  without.rectangle_reasoning = false;
  without.bypass = false;
  auto with = without;
  with.rectangle_reasoning = true;
  const auto plain = CBS(8, 8, {}, agents, without).Solve();
  const auto rectangle = CBS(8, 8, {}, agents, with).Solve();
  ExpectOptimal(plain, 22);
  ExpectOptimal(rectangle, 22);
  EXPECT_LT(rectangle.expanded, plain.expanded);
}

// ---- limits ----

TEST(CBS, NodeLimitReturnsAnAdmissibleLowerBound) {
  auto options = CBSOptions{};
  options.heuristic = HeuristicType::kZero;
  options.corridor_reasoning = false;
  options.bypass = false;
  options.node_limit = 3;
  const auto agents = std::vector<Agent>{{{0, 0}, {6, 2}}, {{6, 0}, {0, 2}}};
  const auto r = CBS(7, 3, CorridorObstacles(), agents, options).Solve();
  EXPECT_FALSE(r.solved);
  EXPECT_LE(r.expanded, 3);
  EXPECT_GE(r.lower_bound, 16);  // both agents' independent costs
  EXPECT_LE(r.lower_bound, 23);
}

TEST(CBS, UnsolvableReportsUnsolvableBound) {
  CBS cbs(3, 1, {Coordinate{1, 0}}, {{Coordinate{0, 0}, Coordinate{2, 0}}});
  EXPECT_EQ(cbs.Solve().lower_bound, CBS::kUnsolvable);
}
