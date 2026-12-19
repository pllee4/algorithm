/*
 * corridor_reasoning.cpp
 *
 * Created on: Dec 10, 2026 23:30
 * Description: Implementation of corridor reasoning, see
 * corridor_reasoning.hpp.
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#include "algorithm/robotics/cbs/corridor_reasoning.hpp"

#include <algorithm>
#include <array>
#include <cstdlib>
#include <deque>
#include <queue>
#include <unordered_set>

namespace pllee4::graph {
namespace {
constexpr int kNever = ConstraintTable::kMaxTimestep;
constexpr std::array<int, 4> kDx = {1, -1, 0, 0};
constexpr std::array<int, 4> kDy = {0, 0, 1, -1};

template <class... Ts>
struct Overloaded : Ts... {
  using Ts::operator()...;
};
template <class... Ts>
Overloaded(Ts...) -> Overloaded<Ts...>;

int Manhattan(const Coordinate &a, const Coordinate &b) {
  return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

std::vector<Coordinate> FreeNeighbours(
    const std::vector<std::vector<bool>> &free, const Coordinate &cell) {
  const int width = static_cast<int>(free.size());
  const int height = free.empty() ? 0 : static_cast<int>(free.front().size());
  auto neighbours = std::vector<Coordinate>{};
  for (int k = 0; k < 4; ++k) {
    const int x = cell.x + kDx[k];
    const int y = cell.y + kDy[k];
    if (x >= 0 && x < width && y >= 0 && y < height && free[x][y])
      neighbours.push_back(Coordinate{x, y});
  }
  return neighbours;
}

bool IsBlockedEdge(
    const std::optional<std::pair<Coordinate, Coordinate>> &blocked_edge,
    const Coordinate &from, const Coordinate &to) {
  if (!blocked_edge) return false;
  const auto &[u, v] = *blocked_edge;
  return ((from == u && to == v) || (from == v && to == u));
}

int IndexIn(const std::vector<Coordinate> &corridor, const Coordinate &cell) {
  const auto it = std::find(corridor.begin(), corridor.end(), cell);
  return (it == corridor.end())
             ? -1
             : static_cast<int>(std::distance(corridor.begin(), it));
}

int Sign(int v) { return (v > 0) - (v < 0); }

/// True for a bound built from a travel time that never happens. Such a
/// bound would make the low level search ~kNever timesteps, so the split is
/// skipped and the conflict is resolved the plain way.
bool Unreachable(int t) { return t >= kNever / 2; }
}  // namespace

int GetTravelTime(
    const std::vector<std::vector<bool>> &free, const Coordinate &start,
    const Coordinate &end, const ConstraintTable &table,
    const std::optional<std::pair<Coordinate, Coordinate>> &blocked_edge,
    int upper_bound) {
  if (table.IsBlocked(start, 0)) return kNever;
  // past the latest constraint nothing changes, so time can be frozen
  const int static_after = table.GetLatestConstraint() + 1;

  struct Entry {
    int f;
    int g;
    Coordinate loc;
    bool operator<(const Entry &other) const {
      if (f != other.f) return f > other.f;
      return g < other.g;
    }
  };
  auto open = std::priority_queue<Entry>{};
  auto closed = std::unordered_set<State, StateHash>{};
  open.push(Entry{Manhattan(start, end), 0, start});
  while (!open.empty()) {
    const auto current = open.top();
    open.pop();
    if (current.loc == end) return current.g;
    if (!closed.insert(State{current.loc, std::min(current.g, static_after)})
             .second)
      continue;

    auto successors = FreeNeighbours(free, current.loc);
    if (current.g < static_after) successors.push_back(current.loc);  // wait
    const int t = current.g + 1;
    for (const auto &next : successors) {
      if (table.IsBlocked(next, t) || table.IsBlocked(current.loc, next, t) ||
          IsBlockedEdge(blocked_edge, current.loc, next))
        continue;
      const int f = t + Manhattan(next, end);
      if (f >= upper_bound) continue;
      if (closed.count(State{next, std::min(t, static_after)}) != 0) continue;
      open.push(Entry{f, t, next});
    }
  }
  return kNever;
}

int CorridorReasoning::GetDegree(const Coordinate &cell) const {
  return static_cast<int>(GetNeighbours(cell).size());
}

std::vector<Coordinate> CorridorReasoning::GetNeighbours(
    const Coordinate &cell) const {
  return FreeNeighbours(free_, cell);
}

std::vector<Coordinate> CorridorReasoning::FindCorridor(
    const Coordinate &loc1, const std::optional<Coordinate> &loc2) const {
  Coordinate root{};
  if (GetDegree(loc1) == 2)
    root = loc1;
  else if (loc2 && GetDegree(*loc2) == 2)
    root = *loc2;
  else
    return {};

  // walk outwards both ways while cells have exactly two neighbours
  const auto ends = GetNeighbours(root);
  auto corridor = std::deque<Coordinate>{root};
  for (int side = 0; side < 2; ++side) {
    auto prev = root;
    auto curr = ends[side];
    (side == 0) ? corridor.push_front(curr) : corridor.push_back(curr);
    while (GetDegree(curr) == 2) {
      const auto neighbours = GetNeighbours(curr);
      const auto next = (neighbours[0] == prev) ? neighbours[1] : neighbours[0];
      if (next == root) return {};  // a ring has no endpoints
      (side == 0) ? corridor.push_front(next) : corridor.push_back(next);
      prev = curr;
      curr = next;
    }
  }
  if (corridor.front() == corridor.back()) return {};  // a loop off one cell
  return {corridor.begin(), corridor.end()};
}

std::optional<CorridorReasoning::Location> CorridorReasoning::GetLocation(
    const Conflict &conflict) {
  if (conflict.constraints1.empty()) return std::nullopt;
  return std::visit(
      Overloaded{
          [](const VertexConstraint &c) -> std::optional<Location> {
            return Location{c.cell, std::nullopt, c.t};
          },
          [](const EdgeConstraint &c) -> std::optional<Location> {
            return Location{c.from, c.to, c.t};
          },
          [](const LeqLengthConstraint &c) -> std::optional<Location> {
            return Location{c.goal, std::nullopt, c.t};  // target conflict
          },
          [](const auto &) -> std::optional<Location> { return std::nullopt; },
      },
      conflict.constraints1.front());
}

int CorridorReasoning::TravelTime(
    const Path &path, int agent, const Coordinate &end,
    const std::vector<Constraint> &constraints,
    const std::optional<std::pair<Coordinate, Coordinate>> &blocked_edge,
    int upper_bound) const {
  const auto table = ConstraintTable(constraints, path.back(), agent);
  return GetTravelTime(free_, path.front(), end, table, blocked_edge,
                       upper_bound);
}

std::optional<Conflict> CorridorReasoning::Run(
    const Conflict &conflict, const Solution &solution,
    const std::vector<Constraint> &constraints,
    const IsSingleton &is_singleton) const {
  const auto where = GetLocation(conflict);
  if (!where) return std::nullopt;
  if (auto corridor =
          FindCorridorTargetConflict(conflict, *where, solution, constraints))
    return corridor;
  return FindPseudoCorridorConflict(conflict, *where, solution, constraints,
                                    is_singleton);
}

std::optional<Conflict> CorridorReasoning::FindCorridorTargetConflict(
    const Conflict &conflict, const Location &where, const Solution &solution,
    const std::vector<Constraint> &constraints) const {
  const auto corridor = FindCorridor(where.loc1, where.loc2);
  if (corridor.empty()) return std::nullopt;
  const int length = static_cast<int>(corridor.size()) - 1;
  const int timestep = where.timestep;

  // Indices into the corridor of where each agent enters (or starts) and
  // leaves (or ends), -1 where that does not happen.
  const std::array<int, 2> a = {conflict.agent1, conflict.agent2};
  std::array<int, 2> entry = {-1, -1};
  std::array<int, 2> exit = {-1, -1};
  std::array<int, 2> start = {-1, -1};
  std::array<int, 2> goal = {-1, -1};
  std::array<int, 2> goal_time = {-1, -1};
  for (int i = 0; i < 2; ++i) {
    const auto &path = solution[a[i]];
    const int size = static_cast<int>(path.size());
    start[i] = IndexIn(corridor, path.front());
    if (start[i] < 0) {
      for (int t = std::min(size, timestep) - 1; t >= 0; --t) {
        if (path[t] == corridor.front()) {
          entry[i] = 0;
          break;
        }
        if (path[t] == corridor.back()) {
          entry[i] = length;
          break;
        }
      }
    }
    goal[i] = IndexIn(corridor, path.back());
    if (goal[i] >= 0) {
      goal_time[i] = size - 1;
    } else {
      for (int t = timestep; t < size - 1; ++t) {
        if (path[t] == corridor.front()) {
          exit[i] = 0;
          goal_time[i] = t;
          break;
        }
        if (path[t] == corridor.back()) {
          exit[i] = length;
          goal_time[i] = t;
          break;
        }
      }
    }
  }
  const std::array<int, 2> from = {std::max(start[0], entry[0]),
                                   std::max(start[1], entry[1])};
  const std::array<int, 2> to = {std::max(goal[0], exit[0]),
                                 std::max(goal[1], exit[1])};
  if (from[0] < 0 || from[1] < 0 || to[0] < 0 || to[1] < 0)
    return std::nullopt;
  // only agents that swap sides inside the corridor are symmetric
  if ((from[0] - from[1]) * (to[0] - to[1]) >= 0) return std::nullopt;

  if (goal[0] >= 0 || goal[1] >= 0) {
    // Corridor-target: `m` ends inside the corridor, so it gets the length
    // split, and the other agent `o` is kept out while `m` is not parked.
    int m = (goal[0] >= 0) ? 0 : 1;
    if (start[1] == goal[1] && start[1] >= 0) m = 1;
    const int o = 1 - m;
    const auto &path_m = solution[a[m]];
    const auto &path_o = solution[a[o]];

    int t_m = TravelTime(path_m, a[m], corridor.front(), constraints,
                         std::nullopt, kNever) - 1;
    int t_o = TravelTime(path_o, a[o], corridor.front(), constraints,
                         std::nullopt, kNever);
    int l1 = std::max(t_m, t_o) + goal[m];
    t_m = TravelTime(path_m, a[m], corridor.back(), constraints, std::nullopt,
                     l1 - length + goal[m]) - 1;
    t_o = TravelTime(path_o, a[o], corridor.back(), constraints, std::nullopt,
                     l1 - length + goal[m]);
    l1 = std::min(l1, std::max(t_m, t_o) + length - goal[m]);
    if (Unreachable(l1)) return std::nullopt;
    // the GLENGTH child would not change m's path
    if (l1 < static_cast<int>(path_m.size()) - 1) return std::nullopt;

    auto c1 = std::vector<Constraint>{
        GLengthConstraint{a[m], corridor[goal[m]], l1}};
    auto c2 = std::vector<Constraint>{
        LeqLengthConstraint{a[m], corridor[goal[m]], l1}};

    const int dir = Sign(to[o] - from[o]);
    if (dir == 0 || to[o] - dir < 0 || to[o] - dir > length)
      return std::nullopt;
    const auto edge = std::make_pair(corridor[to[o]], corridor[to[o] - dir]);
    const int l2 =
        TravelTime(path_o, a[o], edge.first, constraints, edge, kNever) - 1;
    if (Unreachable(l2)) return std::nullopt;
    if (goal[o] >= 0) {
      if (l2 < static_cast<int>(path_o.size()) - 1) return std::nullopt;
      c2.push_back(GLengthConstraint{a[o], edge.first, l2});
    } else {
      // the range would not block o's current path
      if (goal_time[o] >= l2) return std::nullopt;
      c2.push_back(RangeConstraint{a[o], edge.first, 0, l2});
    }
    return Conflict::Corridor(a[m], a[o], timestep, std::move(c1),
                              std::move(c2));
  }

  const int dir = Sign(exit[0] - from[0]);
  if (dir == 0 || exit[0] - dir < 0 || exit[0] - dir > length ||
      exit[1] + dir < 0 || exit[1] + dir > length)
    return std::nullopt;
  const auto range = GetTimeRanges(
      solution, constraints, a[0], a[1], corridor[exit[0]], corridor[exit[1]],
      corridor[exit[0] - dir], corridor[exit[1] + dir], goal_time[0],
      goal_time[1], length);
  if (!range) return std::nullopt;
  return Conflict::Corridor(
      a[0], a[1], timestep,
      {RangeConstraint{a[0], corridor[exit[0]], 0, range->first}},
      {RangeConstraint{a[1], corridor[exit[1]], 0, range->second}});
}

std::optional<Conflict> CorridorReasoning::FindPseudoCorridorConflict(
    const Conflict &conflict, const Location &where, const Solution &solution,
    const std::vector<Constraint> &constraints,
    const IsSingleton &is_singleton) const {
  const int a1 = conflict.agent1;
  const int a2 = conflict.agent2;
  const auto &path1 = solution[a1];
  const auto &path2 = solution[a2];
  const int t = where.timestep;
  if (t < 1) return std::nullopt;

  // both agents must be forced through the swap
  auto forced = [&is_singleton, a1, a2](int t_min, int t_max) {
    for (int step = t_min; step <= t_max; ++step) {
      if (!is_singleton(a1, step) || !is_singleton(a2, step)) return false;
    }
    return true;
  };
  Coordinate endpoint1{};
  Coordinate endpoint2{};
  int lowerbound1 = t;
  int lowerbound2 = t;
  if (!where.loc2) {  // vertex: they meet on loc1 coming from each other's next cell
    const auto size = static_cast<std::size_t>(t + 1);
    if (path1.size() <= size || path2.size() <= size) return std::nullopt;
    if (!(path1[t - 1] == path2[t + 1]) || !(path2[t - 1] == path1[t + 1]))
      return std::nullopt;
    if (!forced(t - 1, t + 1)) return std::nullopt;
    endpoint1 = path1[t + 1];
    endpoint2 = where.loc1;
    lowerbound1 = t + 1;
  } else {  // edge: they swap loc1 <-> loc2
    if (!forced(t - 1, t)) return std::nullopt;
    endpoint1 = *where.loc2;
    endpoint2 = where.loc1;
  }

  const auto range =
      GetTimeRanges(solution, constraints, a1, a2, endpoint1, endpoint2,
                    endpoint2, endpoint1, lowerbound1, lowerbound2, 1);
  if (!range) return std::nullopt;
  return Conflict::Corridor(a1, a2, t,
                            {RangeConstraint{a1, endpoint1, 0, range->first}},
                            {RangeConstraint{a2, endpoint2, 0, range->second}});
}

std::optional<std::pair<int, int>> CorridorReasoning::GetTimeRanges(
    const Solution &solution, const std::vector<Constraint> &constraints,
    int a1, int a2, const Coordinate &endpoint1, const Coordinate &endpoint2,
    const Coordinate &from1, const Coordinate &from2, int lowerbound1,
    int lowerbound2, int corridor_length) const {
  const auto &path1 = solution[a1];
  const auto &path2 = solution[a2];
  const int t1 = TravelTime(path1, a1, endpoint1, constraints, std::nullopt,
                            kNever);
  if (Unreachable(t1) || t1 + corridor_length < lowerbound2)
    return std::nullopt;
  const int t2 = TravelTime(path2, a2, endpoint2, constraints, std::nullopt,
                            kNever);
  if (Unreachable(t2) || t2 + corridor_length < lowerbound1)
    return std::nullopt;
  // the detours, with the corridor blocked in both directions
  const int detour1 =
      TravelTime(path1, a1, endpoint1, constraints,
                 std::make_pair(from1, endpoint1), t2 + corridor_length + 1);
  if (detour1 - 1 < lowerbound1) return std::nullopt;
  const int detour2 =
      TravelTime(path2, a2, endpoint2, constraints,
                 std::make_pair(from2, endpoint2), t1 + corridor_length + 1);
  if (detour2 - 1 < lowerbound2) return std::nullopt;
  return std::make_pair(std::min(detour1 - 1, t2 + corridor_length),
                        std::min(detour2 - 1, t1 + corridor_length));
}

}  // namespace pllee4::graph
