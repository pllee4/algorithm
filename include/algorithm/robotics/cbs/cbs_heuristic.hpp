/*
 * cbs_heuristic.hpp
 *
 * Created on: Dec 10, 2026 22:30
 * Description: Graph arithmetic behind the admissible CBS heuristics (CG, DG
 * and WDG, see Li et al., IJCAI 2019). Each builds a graph over agents whose
 * edges say how much extra cost a pair needs; a (weighted) minimum vertex
 * cover of it lower-bounds the extra cost of the whole solution, because
 * every edge must be paid for by at least one of its two agents.
 *
 * Graphs are dense adjacency matrices: graph[i * n + j] is the weight of
 * edge (i, j), 0 for no edge, and the matrix is symmetric.
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#pragma once

#include <vector>

namespace pllee4::graph {

/**
 * @brief Components at most this large are solved exactly; larger ones fall
 * back to GreedyMatching, which under-estimates and so stays admissible.
 */
inline constexpr int kExactCoverMaxNodes = 8;

/**
 * @brief Size of a minimum vertex cover, ignoring edge weights.
 *
 * Used by CG and DG, whose edges all weigh 1. Each connected component is
 * solved on its own (a cover decomposes over components).
 *
 * @param graph Symmetric n x n adjacency matrix.
 * @param n Number of nodes.
 */
[[nodiscard]] int MinimumVertexCover(const std::vector<int> &graph, int n);

/**
 * @brief Minimum total of non-negative node values x such that
 * x[i] + x[j] >= graph[i * n + j] for every edge.
 *
 * Used by WDG, whose edge weights are each pair's extra cost.
 *
 * @param graph Symmetric n x n weighted adjacency matrix.
 * @param n Number of nodes.
 */
[[nodiscard]] int MinimumWeightedVertexCover(const std::vector<int> &graph,
                                             int n);

/**
 * @brief Total weight of a greedy maximum-weight matching.
 *
 * Matched edges share no node, so every cover pays for each of them
 * separately: the result is a lower bound on the (weighted) vertex cover.
 *
 * @param graph Symmetric n x n weighted adjacency matrix.
 * @param n Number of nodes.
 */
[[nodiscard]] int GreedyMatching(const std::vector<int> &graph, int n);

}  // namespace pllee4::graph
