/*
 * symmetry_reasoning_test.cpp
 *
 * Created on: Dec 11, 2026 01:00
 * Description:
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#include "algorithm/robotics/cbs/corridor_reasoning.hpp"
#include "algorithm/robotics/cbs/rectangle_reasoning.hpp"

#include "gtest/gtest.h"

using namespace pllee4::graph;

namespace {
/**
 * 7x3, row y=1 is a corridor between the two side columns:
 *   . @ @ @ @ @ .
 *   . . . . . . .
 *   . @ @ @ @ @ .
 */
std::vector<std::vector<bool>> CorridorGrid() {
  std::vector<Coordinate> obstacles;
  for (int x = 1; x <= 5; ++x) {
    obstacles.push_back(Coordinate{x, 0});
    obstacles.push_back(Coordinate{x, 2});
  }
  return BuildFreeGrid(7, 3, obstacles);
}

Path Line(Coordinate from, int dx, int dy, int steps) {
  Path path{from};
  for (int i = 0; i < steps; ++i) {
    from = Coordinate{from.x + dx, from.y + dy};
    path.push_back(from);
  }
  return path;
}
}  // namespace

// ---- GetTravelTime ----

TEST(GetTravelTime, ShortestArrivalIgnoringGoal) {
  const auto free = BuildFreeGrid(5, 1, {});
  const ConstraintTable table({}, Coordinate{4, 0});
  EXPECT_EQ(GetTravelTime(free, {0, 0}, {3, 0}, table, std::nullopt,
                          ConstraintTable::kMaxTimestep),
            3);
}

TEST(GetTravelTime, WaitsOutAVertexConstraint) {
  const auto free = BuildFreeGrid(5, 1, {});
  const ConstraintTable table({VertexConstraint{-1, {2, 0}, 2}}, {4, 0});
  EXPECT_EQ(GetTravelTime(free, {0, 0}, {3, 0}, table, std::nullopt,
                          ConstraintTable::kMaxTimestep),
            4);
}

TEST(GetTravelTime, BlockedEdgeForcesADetourOrNever) {
  const auto free = CorridorGrid();
  const ConstraintTable table({}, {6, 1});
  const auto edge = std::make_pair(Coordinate{2, 1}, Coordinate{3, 1});
  EXPECT_EQ(GetTravelTime(free, {0, 1}, {6, 1}, table, edge,
                          ConstraintTable::kMaxTimestep),
            ConstraintTable::kMaxTimestep);
  EXPECT_EQ(GetTravelTime(free, {0, 1}, {6, 1}, table, std::nullopt, 7), 6);
  // the upper bound is exclusive
  EXPECT_EQ(GetTravelTime(free, {0, 1}, {6, 1}, table, std::nullopt, 6),
            ConstraintTable::kMaxTimestep);
}

TEST(GetTravelTime, SealedForeverTerminates) {
  const auto free = BuildFreeGrid(3, 1, {});
  const ConstraintTable table({LeqLengthConstraint{1, {1, 0}, 0}}, {2, 0}, 0);
  EXPECT_EQ(GetTravelTime(free, {0, 0}, {2, 0}, table, std::nullopt,
                          ConstraintTable::kMaxTimestep),
            ConstraintTable::kMaxTimestep);
}

// ---- CorridorReasoning ----

TEST(CorridorReasoning, FindsCorridorWithItsEndpoints) {
  const auto free = CorridorGrid();
  const CorridorReasoning corridor(free);
  EXPECT_EQ(corridor.GetDegree({3, 1}), 2);
  EXPECT_EQ(corridor.GetDegree({0, 1}), 3);
  const auto cells = corridor.FindCorridor({3, 1}, std::nullopt);
  ASSERT_EQ(cells.size(), 7);
  EXPECT_TRUE((cells.front() == Coordinate{0, 1} &&
               cells.back() == Coordinate{6, 1}) ||
              (cells.front() == Coordinate{6, 1} &&
               cells.back() == Coordinate{0, 1}));
}

TEST(CorridorReasoning, NoCorridorInOpenSpace) {
  const auto free = BuildFreeGrid(4, 4, {});
  EXPECT_TRUE(
      CorridorReasoning(free).FindCorridor({1, 1}, Coordinate{2, 1}).empty());
}

TEST(CorridorReasoning, RingHasNoCorridor) {
  // 3x3 with the centre blocked: every cell has degree 2.
  const auto free = BuildFreeGrid(3, 3, {{1, 1}});
  EXPECT_TRUE(CorridorReasoning(free).FindCorridor({0, 1}, std::nullopt).empty());
}

TEST(CorridorReasoning, HeadOnSwapBecomesRangeSplit) {
  // Agent 0: (0,0) -> (6,2), agent 1: (6,0) -> (0,2), both through the
  // corridor; they meet on (3,1) at t=4. Each child bans one agent from the
  // corridor end it would leave by, for as long as the other needs.
  const auto free = CorridorGrid();
  Path path0 = {{0, 0}};
  for (const auto &c : Line({0, 1}, 1, 0, 6)) path0.push_back(c);
  path0.push_back({6, 2});
  Path path1 = {{6, 0}};
  for (const auto &c : Line({6, 1}, -1, 0, 6)) path1.push_back(c);
  path1.push_back({0, 2});
  const auto vertex = Conflict::Vertex(0, 1, {3, 1}, 4);
  const auto upgraded = CorridorReasoning(free).Run(
      vertex, {path0, path1}, {}, [](int, int) { return true; });
  ASSERT_TRUE(upgraded.has_value());
  EXPECT_EQ(upgraded->type, Conflict::Type::kCorridor);
  ASSERT_EQ(upgraded->constraints1.size(), 1);
  ASSERT_EQ(upgraded->constraints2.size(), 1);
  const auto *range1 = std::get_if<RangeConstraint>(&upgraded->constraints1[0]);
  const auto *range2 = std::get_if<RangeConstraint>(&upgraded->constraints2[0]);
  ASSERT_NE(range1, nullptr);
  ASSERT_NE(range2, nullptr);
  // No detour exists, so each waits until the other could have reached its
  // own far end (7 steps) and crossed all 6 corridor edges: 7 + 6 = 13.
  EXPECT_EQ(range1->agent, 0);
  EXPECT_TRUE((range1->cell == Coordinate{6, 1}));
  EXPECT_EQ(range1->t_min, 0);
  EXPECT_EQ(range1->t, 13);
  EXPECT_EQ(range2->agent, 1);
  EXPECT_TRUE((range2->cell == Coordinate{0, 1}));
  EXPECT_EQ(range2->t, 13);
}

TEST(CorridorReasoning, SameDirectionIsNotACorridorConflict) {
  // Both move right through the corridor; agent 1, ahead, stalls on (2,1).
  const auto free = CorridorGrid();
  const Solution solution = {Line({0, 1}, 1, 0, 6),
                             {{1, 1}, {2, 1}, {2, 1}, {3, 1}, {4, 1}}};
  const auto vertex = Conflict::Vertex(0, 1, {2, 1}, 2);
  EXPECT_FALSE(CorridorReasoning(free)
                   .Run(vertex, solution, {}, [](int, int) { return true; })
                   .has_value());
}

// ---- FindRectangleConflict ----

TEST(RectangleReasoning, DiagonalCrossingBecomesBarrierSplit) {
  // 8x8 empty grid. Agent 0: (6,1) -> (1,7), agent 1: (7,2) -> (0,5), both
  // moving -x +y, and colliding on (4,3) at t=4.
  const auto free = BuildFreeGrid(8, 8, {});
  const Path path0 = {{6, 1}, {5, 1}, {4, 1}, {4, 2}, {4, 3}, {3, 3},
                      {2, 3}, {1, 3}, {1, 4}, {1, 5}, {1, 6}, {1, 7}};
  const Path path1 = {{7, 2}, {6, 2}, {5, 2}, {5, 3}, {4, 3}, {3, 3},
                      {2, 3}, {1, 3}, {0, 3}, {0, 4}, {0, 5}};
  const auto mdd0 = MDD(free, ComputeHeuristic(free, {1, 7}), {6, 1}, {1, 7},
                        {}, 0, 11);
  const auto mdd1 = MDD(free, ComputeHeuristic(free, {0, 5}), {7, 2}, {0, 5},
                        {}, 1, 10);
  const auto rectangle =
      FindRectangleConflict({path0, path1}, 4, 0, 1, mdd0, mdd1);
  ASSERT_TRUE(rectangle.has_value());
  EXPECT_EQ(rectangle->type, Conflict::Type::kRectangle);
  ASSERT_FALSE(rectangle->constraints1.empty());
  ASSERT_FALSE(rectangle->constraints2.empty());
  for (const auto &c : rectangle->constraints1) {
    ASSERT_TRUE(std::holds_alternative<BarrierConstraint>(c));
    EXPECT_EQ(GetAgent(c), 0);
  }
  for (const auto &c : rectangle->constraints2) EXPECT_EQ(GetAgent(c), 1);
}

TEST(RectangleReasoning, OppositeDirectionsAreNotARectangle) {
  const auto free = BuildFreeGrid(5, 1, {});
  const Path path0 = Line({0, 0}, 1, 0, 4);
  const Path path1 = Line({4, 0}, -1, 0, 4);
  const auto mdd0 =
      MDD(free, ComputeHeuristic(free, {4, 0}), {0, 0}, {4, 0}, {}, 0, 4);
  const auto mdd1 =
      MDD(free, ComputeHeuristic(free, {0, 0}), {4, 0}, {0, 0}, {}, 1, 4);
  EXPECT_FALSE(
      FindRectangleConflict({path0, path1}, 2, 0, 1, mdd0, mdd1).has_value());
}
