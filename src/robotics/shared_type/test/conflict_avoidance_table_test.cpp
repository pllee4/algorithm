/*
 * conflict_avoidance_table_test.cpp
 *
 * Created on: Dec 10, 2026 22:00
 * Description:
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#include "algorithm/robotics/shared_type/conflict_avoidance_table.hpp"

#include "gtest/gtest.h"

using namespace pllee4::graph;

TEST(ConflictAvoidanceTable, EmptyTableHasNoConflicts) {
  ConflictAvoidanceTable cat;
  EXPECT_TRUE(cat.Empty());
  EXPECT_EQ(cat.NumConflicts(Coordinate{0, 0}, Coordinate{1, 0}, 1), 0);
}

TEST(ConflictAvoidanceTable, VertexConflictInTransit) {
  ConflictAvoidanceTable cat;
  cat.AddPath({Coordinate{0, 0}, Coordinate{1, 0}, Coordinate{2, 0}});
  EXPECT_FALSE(cat.Empty());
  EXPECT_EQ(cat.NumConflicts(Coordinate{1, 1}, Coordinate{1, 0}, 1), 1);
  EXPECT_EQ(cat.NumConflicts(Coordinate{1, 1}, Coordinate{1, 0}, 2), 0);
}

TEST(ConflictAvoidanceTable, ParkedAgentBlocksGoalForever) {
  ConflictAvoidanceTable cat;
  cat.AddPath({Coordinate{0, 0}, Coordinate{1, 0}});
  EXPECT_EQ(cat.NumConflicts(Coordinate{2, 0}, Coordinate{1, 0}, 0), 0);
  EXPECT_EQ(cat.NumConflicts(Coordinate{2, 0}, Coordinate{1, 0}, 1), 1);
  EXPECT_EQ(cat.NumConflicts(Coordinate{2, 0}, Coordinate{1, 0}, 50), 1);
}

TEST(ConflictAvoidanceTable, SwapCountsAsEdgeConflict) {
  ConflictAvoidanceTable cat;
  cat.AddPath({Coordinate{1, 0}, Coordinate{0, 0}, Coordinate{0, 1}});
  // moving (0,0) -> (1,0) at t=1 swaps with the recorded (1,0) -> (0,0)
  EXPECT_EQ(cat.NumConflicts(Coordinate{0, 0}, Coordinate{1, 0}, 1), 1);
  // waiting is never a swap
  EXPECT_EQ(cat.NumConflicts(Coordinate{0, 0}, Coordinate{0, 0}, 1), 1);
}

TEST(ConflictAvoidanceTable, CountsEveryPath) {
  ConflictAvoidanceTable cat;
  cat.AddPath({Coordinate{0, 0}, Coordinate{1, 0}});
  cat.AddPath({Coordinate{2, 0}, Coordinate{1, 0}, Coordinate{1, 1}});
  EXPECT_EQ(cat.NumConflicts(Coordinate{1, 1}, Coordinate{1, 0}, 1), 2);
}
