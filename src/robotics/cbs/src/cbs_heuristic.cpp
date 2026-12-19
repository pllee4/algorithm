/*
 * cbs_heuristic.cpp
 *
 * Created on: Dec 10, 2026 22:30
 * Description: Implementation of the CBS heuristic graph arithmetic, see
 * cbs_heuristic.hpp.
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#include "algorithm/robotics/cbs/cbs_heuristic.hpp"

#include <algorithm>
#include <limits>
#include <queue>

namespace pllee4::graph {
namespace {
constexpr int kNoCover = std::numeric_limits<int>::max();

/// Connected components with at least one edge, as lists of node indices.
std::vector<std::vector<int>> Components(const std::vector<int> &graph,
                                         int n) {
  auto components = std::vector<std::vector<int>>{};
  auto done = std::vector<bool>(n, false);
  for (int i = 0; i < n; ++i) {
    if (done[i]) continue;
    auto component = std::vector<int>{};
    auto frontier = std::queue<int>{};
    frontier.push(i);
    done[i] = true;
    while (!frontier.empty()) {
      const int j = frontier.front();
      frontier.pop();
      component.push_back(j);
      for (int k = 0; k < n; ++k) {
        if (graph[j * n + k] > 0 && !done[k]) {
          done[k] = true;
          frontier.push(k);
        }
      }
    }
    if (component.size() > 1) components.push_back(std::move(component));
  }
  return components;
}

/// The component's own adjacency matrix, re-indexed 0..size-1.
std::vector<int> Subgraph(const std::vector<int> &graph, int n,
                          const std::vector<int> &nodes) {
  const int m = static_cast<int>(nodes.size());
  auto sub = std::vector<int>(m * m, 0);
  for (int i = 0; i < m; ++i) {
    for (int j = 0; j < m; ++j) sub[i * m + j] = graph[nodes[i] * n + nodes[j]];
  }
  return sub;
}

/**
 * Branch and bound: is there a vertex cover of size <= k? Some endpoint of
 * any uncovered edge must be in the cover, so recurse on both choices.
 */
bool KVertexCover(std::vector<int> &graph, int n, int num_nodes, int num_edges,
                  int k) {
  if (num_edges == 0) return true;
  if (k <= 0 || num_edges > k * (num_nodes - 1)) return false;

  int u = -1;
  int v = -1;
  for (int i = 0; i < n && u < 0; ++i) {
    for (int j = i + 1; j < n; ++j) {
      if (graph[i * n + j] > 0) {
        u = i;
        v = j;
        break;
      }
    }
  }
  for (const int chosen : {u, v}) {
    auto removed = std::vector<int>{};
    for (int j = 0; j < n; ++j) {
      if (graph[chosen * n + j] > 0) {
        removed.push_back(j);
        graph[chosen * n + j] = 0;
        graph[j * n + chosen] = 0;
      }
    }
    const int remaining = num_edges - static_cast<int>(removed.size());
    const bool found = KVertexCover(graph, n, num_nodes - 1, remaining, k - 1);
    for (const int j : removed) {
      graph[chosen * n + j] = 1;
      graph[j * n + chosen] = 1;
    }
    if (found) return true;
  }
  return false;
}

/**
 * Exhaustive search over node values, abandoning a branch once it reaches
 * the best total found so far. Each node starts at the least value its
 * already-assigned neighbours force on it.
 */
void WeightedCoverSearch(const std::vector<int> &graph, int n,
                         const std::vector<int> &range, std::vector<int> &x,
                         int i, int sum, int &best) {
  if (sum >= best) return;
  if (i == n) {
    best = sum;
    return;
  }
  int min_value = 0;
  for (int j = 0; j < i; ++j)
    min_value = std::max(min_value, graph[j * n + i] - x[j]);
  for (int value = min_value; value <= range[i]; ++value) {
    x[i] = value;
    WeightedCoverSearch(graph, n, range, x, i + 1, sum + value, best);
  }
}
}  // namespace

int MinimumVertexCover(const std::vector<int> &graph, int n) {
  int total = 0;
  for (const auto &nodes : Components(graph, n)) {
    const int m = static_cast<int>(nodes.size());
    if (m == 2) {
      total += 1;
      continue;
    }
    auto sub = Subgraph(graph, n, nodes);
    for (auto &w : sub) w = (w > 0) ? 1 : 0;
    if (m > kExactCoverMaxNodes) {
      total += GreedyMatching(sub, m);
      continue;
    }
    int num_edges = 0;
    for (int i = 0; i < m; ++i) {
      for (int j = i + 1; j < m; ++j) num_edges += sub[i * m + j];
    }
    for (int k = 1; k < m; ++k) {
      if (KVertexCover(sub, m, m, num_edges, k)) {
        total += k;
        break;
      }
    }
  }
  return total;
}

int MinimumWeightedVertexCover(const std::vector<int> &graph, int n) {
  int total = 0;
  for (const auto &nodes : Components(graph, n)) {
    const int m = static_cast<int>(nodes.size());
    const auto sub = Subgraph(graph, n, nodes);
    if (m == 2) {
      total += sub[1];
      continue;
    }
    if (m > kExactCoverMaxNodes) {
      total += GreedyMatching(sub, m);
      continue;
    }
    // no node ever needs more than its heaviest edge
    auto range = std::vector<int>(m, 0);
    for (int i = 0; i < m; ++i) {
      for (int j = 0; j < m; ++j) range[i] = std::max(range[i], sub[i * m + j]);
    }
    auto x = std::vector<int>(m, 0);
    int best = kNoCover;
    WeightedCoverSearch(sub, m, range, x, 0, 0, best);
    total += best;
  }
  return total;
}

int GreedyMatching(const std::vector<int> &graph, int n) {
  int total = 0;
  auto used = std::vector<bool>(n, false);
  while (true) {
    int best = 0;
    int u = -1;
    int v = -1;
    for (int i = 0; i < n; ++i) {
      if (used[i]) continue;
      for (int j = i + 1; j < n; ++j) {
        if (!used[j] && graph[i * n + j] > best) {
          best = graph[i * n + j];
          u = i;
          v = j;
        }
      }
    }
    if (best == 0) return total;
    total += best;
    used[u] = true;
    used[v] = true;
  }
}

}  // namespace pllee4::graph
