/*
 * rectangle_reasoning.cpp
 *
 * Created on: Dec 11, 2026 00:30
 * Description: Implementation of rectangle reasoning, see
 * rectangle_reasoning.hpp.
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#include "algorithm/robotics/cbs/rectangle_reasoning.hpp"

#include <algorithm>
#include <cstdlib>

namespace pllee4::graph {
namespace {
int Manhattan(const Coordinate &a, const Coordinate &b) {
  return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

/**
 * Segments s1 -> g1 and s2 -> g2 form a rectangle conflict: they move in
 * the same direction on both axes, neither start lies between the other
 * agent's start and the rectangle, and the rectangle is more than one cell.
 */
bool IsRectangleConflict(const Coordinate &s1, const Coordinate &s2,
                         const Coordinate &g1, const Coordinate &g2) {
  return !(s1 == s2 || s1 == g1 || s2 == g2 ||
           (s1.x - g1.x) * (s2.x - g2.x) < 0 ||
           (s1.y - g1.y) * (s2.y - g2.y) < 0 ||
           ((s2.x - s1.x) * (s1.x - g1.x) < 0 &&
            (s2.y - s1.y) * (s1.y - g1.y) < 0) ||
           ((s1.x - s2.x) * (s2.x - g2.x) < 0 &&
            (s1.y - s2.y) * (s2.y - g2.y) < 0) ||
           (s1.x == g1.x && s2.y == g2.y) || (s1.y == g1.y && s2.x == g2.x));
}

/// 2 if cardinal, 1 if semi-cardinal, 0 if non-cardinal.
int ClassifyRectangleConflict(const Coordinate &s1, const Coordinate &s2,
                              const Coordinate &g1, const Coordinate &g2,
                              const Coordinate &rg) {
  int cardinal1 = 0;
  int cardinal2 = 0;
  if ((s1.x == s2.x && (s1.y - s2.y) * (s2.y - rg.y) >= 0) ||
      (s1.x != s2.x && (s1.x - s2.x) * (s2.x - rg.x) < 0)) {
    if (rg.x == g1.x) cardinal1 = 1;
    if (rg.y == g2.y) cardinal2 = 1;
  } else {
    if (rg.y == g1.y) cardinal1 = 1;
    if (rg.x == g2.x) cardinal2 = 1;
  }
  return cardinal1 + cardinal2;
}

/// Corner of the rectangle where both agents have entered.
Coordinate GetRs(const Coordinate &s1, const Coordinate &s2,
                 const Coordinate &g1) {
  auto corner = [](int s1, int s2, int g1) {
    if (s1 == g1) return s1;
    return (s1 < g1) ? std::max(s1, s2) : std::min(s1, s2);
  };
  return Coordinate{corner(s1.x, s2.x, g1.x), corner(s1.y, s2.y, g1.y)};
}

/// Corner of the rectangle where the first agent leaves.
Coordinate GetRg(const Coordinate &s1, const Coordinate &g1,
                 const Coordinate &g2) {
  auto corner = [](int s1, int g1, int g2) {
    if (s1 == g1) return g1;
    return (s1 < g1) ? std::min(g1, g2) : std::max(g1, g2);
  };
  return Coordinate{corner(s1.x, g1.x, g2.x), corner(s1.y, g1.y, g2.y)};
}

/// Timesteps before the conflict the agent is forced through, on a
/// Manhattan-optimal way to the conflict cell.
std::vector<int> GetStartCandidates(const Path &path, const MDD &mdd,
                                    int timestep) {
  auto starts = std::vector<int>{};
  for (int t = 0; t <= timestep; ++t) {
    if (mdd.IsSingleton(t) &&
        Manhattan(path[t], path[timestep]) == timestep - t)
      starts.push_back(t);
  }
  return starts;
}

/// Timesteps after the conflict the agent is forced through, on a
/// Manhattan-optimal way from the conflict cell.
std::vector<int> GetGoalCandidates(const Path &path, const MDD &mdd,
                                   int timestep) {
  auto goals = std::vector<int>{};
  for (int t = static_cast<int>(path.size()) - 1; t >= timestep; --t) {
    if (mdd.IsSingleton(t) &&
        Manhattan(path[t], path[timestep]) == t - timestep)
      goals.push_back(t);
  }
  return goals;
}

bool InLevel(const MDD &mdd, int t, const Coordinate &cell) {
  const auto &level = mdd.GetLevel(t);
  return std::find(level.begin(), level.end(), cell) != level.end();
}

/**
 * Modified barrier along the rectangle edge through `rg`: cells with
 * coordinate `fixed` on one axis, from `ri` to `rg` on the other, the cell
 * at `rg` reached at `rg_t`. Only the stretches the MDD uses are blocked.
 *
 * @param fixed_x Whether the edge is at fixed x (else at fixed y).
 * @return false if the MDD never uses the edge.
 */
bool AddModifiedBarrier(int agent, const MDD &mdd, bool fixed_x, int fixed,
                        int ri, int rg, int rg_t,
                        std::vector<Constraint> &constraints) {
  const int sign = (ri < rg) ? 1 : -1;
  const int ri_t = rg_t - std::abs(ri - rg);
  auto cell_at = [&](int t) {
    const int v = ri + (t - ri_t) * sign;
    return fixed_x ? Coordinate{fixed, v} : Coordinate{v, fixed};
  };
  const int t_min = std::max(ri_t, 0);
  const int t_max = std::min(rg_t, mdd.GetNumLevels() - 1);
  int t1 = -1;  // start of the current stretch in the MDD, -1 if none
  for (int t2 = t_min; t2 <= t_max; ++t2) {
    const bool used = InLevel(mdd, t2, cell_at(t2));
    if (!used && t1 >= 0) {  // block [t1, t2)
      constraints.push_back(
          BarrierConstraint{agent, cell_at(t1), cell_at(t2 - 1), t2 - 1});
      t1 = -1;
      continue;
    }
    if (used && t1 < 0) t1 = t2;
    if (used && t2 == t_max)  // block [t1, t2]
      constraints.push_back(
          BarrierConstraint{agent, cell_at(t1), cell_at(t2), t2});
  }
  return !constraints.empty();
}

/**
 * One agent gets the barrier on the rectangle's edge at Rg's x, the other
 * the one at Rg's y, depending on which way each enters the rectangle.
 */
bool AddModifiedBarrierConstraints(int a1, int a2, const Coordinate &rs,
                                   const Coordinate &rg, const Coordinate &s1,
                                   const Coordinate &s2, int rg_t,
                                   const MDD &mdd1, const MDD &mdd2,
                                   std::vector<Constraint> &constraints1,
                                   std::vector<Constraint> &constraints2) {
  auto at_rg_x = [&](int agent, const MDD &mdd, auto &constraints) {
    return AddModifiedBarrier(agent, mdd, true, rg.x, rs.y, rg.y, rg_t,
                              constraints);
  };
  auto at_rg_y = [&](int agent, const MDD &mdd, auto &constraints) {
    return AddModifiedBarrier(agent, mdd, false, rg.y, rs.x, rg.x, rg_t,
                              constraints);
  };
  const bool first_at_rg_y =
      (s1.x == s2.x) ? ((s1.y - s2.y) * (s2.y - rg.y) >= 0)
                     : !((s1.x - s2.x) * (s2.x - rg.x) >= 0);
  if (first_at_rg_y)
    return at_rg_y(a1, mdd1, constraints1) && at_rg_x(a2, mdd2, constraints2);
  return at_rg_x(a1, mdd1, constraints1) && at_rg_y(a2, mdd2, constraints2);
}

/// Whether the agent parks on its goal, or is on `cell`, at `t`.
bool Traverses(const Path &path, const Coordinate &cell, int t) {
  if (t >= static_cast<int>(path.size())) return path.back() == cell;
  return (t >= 0 && path[t] == cell);
}

/// The constraints must block the current path, or the child would not
/// change it and the search would not progress.
bool Blocks(const Path &path, const std::vector<Constraint> &constraints) {
  for (const auto &constraint : constraints) {
    const auto *barrier = std::get_if<BarrierConstraint>(&constraint);
    if (barrier == nullptr) continue;
    for (const auto &state : DecodeBarrier(*barrier)) {
      if (Traverses(path, state.at, state.t)) return true;
    }
  }
  return false;
}
}  // namespace

std::optional<Conflict> FindRectangleConflict(const Solution &solution,
                                              int timestep, int a1, int a2,
                                              const MDD &mdd1,
                                              const MDD &mdd2) {
  const auto &path1 = solution[a1];
  const auto &path2 = solution[a2];
  const auto location = path1[timestep];
  const auto s1s = GetStartCandidates(path1, mdd1, timestep);
  const auto g1s = GetGoalCandidates(path1, mdd1, timestep);
  const auto s2s = GetStartCandidates(path2, mdd2, timestep);
  const auto g2s = GetGoalCandidates(path2, mdd2, timestep);

  auto rectangle = std::optional<Conflict>{};
  int type = -1;
  int area = 0;
  for (const int t1_start : s1s) {
    for (const int t1_end : g1s) {
      const auto s1 = path1[t1_start];
      const auto g1 = path1[t1_end];
      if (Manhattan(s1, g1) != t1_end - t1_start) continue;
      for (const int t2_start : s2s) {
        for (const int t2_end : g2s) {
          const auto s2 = path2[t2_start];
          const auto g2 = path2[t2_end];
          if (Manhattan(s2, g2) != t2_end - t2_start) continue;
          if (!IsRectangleConflict(s1, s2, g1, g2)) continue;
          const auto rg = GetRg(s1, g1, g2);
          const auto rs = GetRs(s1, s2, g1);
          const int new_area =
              (std::abs(rs.x - rg.x) + 1) * (std::abs(rs.y - rg.y) + 1);
          const int new_type = ClassifyRectangleConflict(s1, s2, g1, g2, rg);
          if (new_type < type || (new_type == type && new_area <= area))
            continue;

          const int rg_t = timestep + Manhattan(rg, location);
          auto constraints1 = std::vector<Constraint>{};
          auto constraints2 = std::vector<Constraint>{};
          if (!AddModifiedBarrierConstraints(a1, a2, rs, rg, s1, s2, rg_t,
                                             mdd1, mdd2, constraints1,
                                             constraints2) ||
              !Blocks(path1, constraints1) || !Blocks(path2, constraints2))
            continue;
          type = new_type;
          area = new_area;
          rectangle = Conflict::Rectangle(a1, a2, timestep,
                                          std::move(constraints1),
                                          std::move(constraints2));
          rectangle->priority = (type == 2)   ? Conflict::Priority::kCardinal
                                : (type == 1) ? Conflict::Priority::kSemi
                                              : Conflict::Priority::kNon;
          if (type == 2) return rectangle;
        }
      }
    }
  }
  return rectangle;
}

}  // namespace pllee4::graph
