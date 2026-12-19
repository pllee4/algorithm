/*
 * cbs_heuristic_test.cpp
 *
 * Created on: Dec 10, 2026 22:30
 * Description:
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#include "algorithm/robotics/cbs/cbs_heuristic.hpp"

#include "gtest/gtest.h"

using namespace pllee4::graph;

namespace {
/// Symmetric n x n matrix from a list of weighted edges.
std::vector<int> Graph(int n, const std::vector<std::vector<int>> &edges) {
  auto graph = std::vector<int>(n * n, 0);
  for (const auto &e : edges) {
    graph[e[0] * n + e[1]] = e[2];
    graph[e[1] * n + e[0]] = e[2];
  }
  return graph;
}
}  // namespace

// ---- MinimumVertexCover ----

TEST(MinimumVertexCover, NoEdges) {
  EXPECT_EQ(MinimumVertexCover(Graph(4, {}), 4), 0);
}

TEST(MinimumVertexCover, SingleEdge) {
  EXPECT_EQ(MinimumVertexCover(Graph(3, {{0, 2, 1}}), 3), 1);
}

TEST(MinimumVertexCover, Triangle) {
  EXPECT_EQ(MinimumVertexCover(Graph(3, {{0, 1, 1}, {1, 2, 1}, {0, 2, 1}}), 3),
            2);
}

TEST(MinimumVertexCover, StarIsCoveredByItsCentre) {
  EXPECT_EQ(MinimumVertexCover(
                Graph(5, {{0, 1, 1}, {0, 2, 1}, {0, 3, 1}, {0, 4, 1}}), 5),
            1);
}

TEST(MinimumVertexCover, SumsOverComponents) {
  // a path of 3 nodes (cover 1) plus a disjoint edge (cover 1)
  EXPECT_EQ(MinimumVertexCover(Graph(5, {{0, 1, 1}, {1, 2, 1}, {3, 4, 1}}), 5),
            2);
}

TEST(MinimumVertexCover, IgnoresWeights) {
  EXPECT_EQ(MinimumVertexCover(Graph(3, {{0, 1, 5}, {1, 2, 7}}), 3), 1);
}

TEST(MinimumVertexCover, LargeComponentFallsBackToMatching) {
  // A path of 10 nodes: the exact cover is 5 and so is a maximal matching.
  auto edges = std::vector<std::vector<int>>{};
  for (int i = 0; i + 1 < 10; ++i) edges.push_back({i, i + 1, 1});
  const auto mvc = MinimumVertexCover(Graph(10, edges), 10);
  EXPECT_LE(mvc, 5);
  EXPECT_GE(mvc, 1);
}

// ---- MinimumWeightedVertexCover ----

TEST(MinimumWeightedVertexCover, SingleEdgeIsItsWeight) {
  EXPECT_EQ(MinimumWeightedVertexCover(Graph(2, {{0, 1, 3}}), 2), 3);
}

TEST(MinimumWeightedVertexCover, SharedNodePaysForBoth) {
  // 0-1 weighs 2, 1-2 weighs 3: x1 = 3 covers both.
  EXPECT_EQ(MinimumWeightedVertexCover(Graph(3, {{0, 1, 2}, {1, 2, 3}}), 3), 3);
}

TEST(MinimumWeightedVertexCover, TriangleSplitsTheCost) {
  // Each edge weighs 2; x = (1, 1, 1) satisfies every x[i] + x[j] >= 2.
  EXPECT_EQ(MinimumWeightedVertexCover(
                Graph(3, {{0, 1, 2}, {1, 2, 2}, {0, 2, 2}}), 3),
            3);
}

TEST(MinimumWeightedVertexCover, UnitWeightsMatchVertexCover) {
  const auto graph = Graph(4, {{0, 1, 1}, {1, 2, 1}, {2, 3, 1}, {3, 0, 1}});
  EXPECT_EQ(MinimumWeightedVertexCover(graph, 4), MinimumVertexCover(graph, 4));
}

// ---- GreedyMatching ----

TEST(GreedyMatching, PicksHeaviestDisjointEdges) {
  // 0-1 (5), 1-2 (4), 2-3 (1): takes 5 then 1.
  EXPECT_EQ(GreedyMatching(Graph(4, {{0, 1, 5}, {1, 2, 4}, {2, 3, 1}}), 4), 6);
}

TEST(GreedyMatching, NeverExceedsWeightedCover) {
  const auto graph = Graph(5, {{0, 1, 2}, {1, 2, 3}, {2, 3, 1}, {3, 4, 2}});
  EXPECT_LE(GreedyMatching(graph, 5), MinimumWeightedVertexCover(graph, 5));
}
