/*
 * cbs.cpp
 *
 * Created on: Oct 04, 2026 10:00
 * Description: Implementation of CBS high-level search, see cbs.hpp.
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#include "algorithm/robotics/cbs/cbs.hpp"

#include <algorithm>
#include <memory>
#include <numeric>
#include <queue>
#include <unordered_set>

#include "algorithm/robotics/cbs/cbs_heuristic.hpp"
#include "algorithm/robotics/cbs/corridor_reasoning.hpp"
#include "algorithm/robotics/cbs/rectangle_reasoning.hpp"
#include "algorithm/robotics/shared_type/conflict_avoidance_table.hpp"

namespace pllee4::graph {
namespace {
/// Expansion budget of a WDG 2-agent sub-problem, as CBSH2-RTC.
constexpr int kSubProblemNodeLimit = 10;

template <class... Ts>
struct Overloaded : Ts... {
  using Ts::operator()...;
};
template <class... Ts>
Overloaded(Ts...) -> Overloaded<Ts...>;

std::array<int, 7> Encode(const Constraint &constraint) {
  return std::visit(
      Overloaded{
          [](const VertexConstraint &c) {
            return std::array<int, 7>{0, c.agent, c.cell.x, c.cell.y, 0, 0, c.t};
          },
          [](const EdgeConstraint &c) {
            return std::array<int, 7>{1,      c.agent, c.from.x, c.from.y,
                                      c.to.x, c.to.y,  c.t};
          },
          [](const LeqLengthConstraint &c) {
            return std::array<int, 7>{2, c.agent, c.goal.x, c.goal.y, 0, 0, c.t};
          },
          [](const GLengthConstraint &c) {
            return std::array<int, 7>{3, c.agent, c.goal.x, c.goal.y, 0, 0, c.t};
          },
          [](const RangeConstraint &c) {
            return std::array<int, 7>{4, c.agent, c.cell.x, c.cell.y,
                                      c.t_min, 0, c.t};
          },
          [](const BarrierConstraint &c) {
            return std::array<int, 7>{5,      c.agent, c.from.x, c.from.y,
                                      c.to.x, c.to.y,  c.t};
          },
      },
      constraint);
}

/// True if the constraint restricts `agent`: it names the agent, names no
/// agent, or is a LEQLENGTH, which blocks a goal for every other agent.
bool Restricts(const Constraint &constraint, int agent) {
  const int owner = GetAgent(constraint);
  return (owner < 0 || owner == agent ||
          std::holds_alternative<LeqLengthConstraint>(constraint));
}

/**
 * Keeps the constraints that restrict `a1` or `a2`, renumbering them 0 and 1.
 * Any other owner becomes 2, so its LEQLENGTH still blocks both.
 */
std::vector<Constraint> ToSubProblem(const std::vector<Constraint> &constraints,
                                     int a1, int a2) {
  auto sub = std::vector<Constraint>{};
  for (auto constraint : constraints) {
    if (!Restricts(constraint, a1) && !Restricts(constraint, a2)) continue;
    std::visit(
        [a1, a2](auto &c) {
          if (c.agent >= 0) c.agent = (c.agent == a1) ? 0 : (c.agent == a2) ? 1 : 2;
        },
        constraint);
    sub.push_back(constraint);
  }
  return sub;
}

int PairIndex(const Conflict &conflict, int num_agents) {
  return std::min(conflict.agent1, conflict.agent2) * num_agents +
         std::max(conflict.agent1, conflict.agent2);
}

int CountConflictingPairs(
    const std::vector<std::shared_ptr<const Conflict>> &conflicts,
    const std::vector<std::shared_ptr<const Conflict>> &unknown,
    int num_agents) {
  auto pairs = std::unordered_set<int>{};
  for (const auto &c : conflicts) pairs.insert(PairIndex(*c, num_agents));
  for (const auto &c : unknown) pairs.insert(PairIndex(*c, num_agents));
  return static_cast<int>(pairs.size());
}
}  // namespace

std::size_t CBS::ConstraintKeyHash::operator()(
    const ConstraintKey &key) const noexcept {
  std::size_t hash = key.size();
  for (const auto &row : key) {
    for (const int v : row) hash = hash * 1000003u ^ std::hash<int>{}(v);
  }
  return hash;
}

CBS::CBS(int width, int height, const std::vector<Coordinate> &obstacles,
         const std::vector<Agent> &agents, CBSOptions options)
    : options_(options),
      free_(std::make_shared<const std::vector<std::vector<bool>>>(
          BuildFreeGrid(width, height, obstacles))),
      agents_(agents),
      mdd_cache_(agents.size()) {
  planners_.reserve(agents.size());
  heuristics_.reserve(agents.size());
  for (int i = 0; i < static_cast<int>(agents.size()); ++i) {
    heuristics_.push_back(std::make_shared<const std::vector<std::vector<int>>>(
        ComputeHeuristic(*free_, agents[i].goal)));
    auto planner = std::make_shared<SpaceTimeAstar>();
    planner->SetMapStorageSize(width, height);
    planner->SetOccupiedGrid(obstacles);
    planner->SetStartAndDestination(agents[i].start, agents[i].goal);
    planners_.push_back(std::move(planner));
  }
}

CBS::CBS(const CBS &parent, int a1, int a2,
         std::vector<Constraint> constraints, Solution paths,
         CBSOptions options)
    : options_(options),
      free_(parent.free_),
      agents_{parent.agents_[a1], parent.agents_[a2]},
      planners_{parent.planners_[a1], parent.planners_[a2]},
      heuristics_{parent.heuristics_[a1], parent.heuristics_[a2]},
      initial_constraints_(std::move(constraints)),
      initial_paths_(std::move(paths)),
      mdd_cache_(2) {}

Path CBS::PlanAgent(int agent, const std::vector<Constraint> &constraints,
                    const Solution &solution) {
  ConstraintTable ct(constraints, agents_[agent].goal, agent);
  if (ct.GetHoldingTime() >= ConstraintTable::kMaxTimestep) return {};

  auto cat = ConflictAvoidanceTable{};
  for (int other = 0; other < static_cast<int>(solution.size()); ++other) {
    if (other != agent) cat.AddPath(solution[other]);
  }
  // planners are shared with sub-problems, so set every input each time
  auto &planner = *planners_[agent];
  planner.SetAgent(agent);
  planner.SetConstraints(constraints);
  planner.SetConflictAvoidanceTable(&cat);
  auto path = planner.FindPath() ? planner.GetPath().value_or(Path{}) : Path{};
  planner.SetConflictAvoidanceTable(nullptr);
  return path;
}

Solution CBS::GetSolution(const CTNode &node) const {
  auto solution = Solution(agents_.size());
  auto found = std::vector<bool>(agents_.size(), false);
  const CTNode *current = &node;
  while (current != nullptr) {
    for (const auto &[agent, path] : current->new_paths) {
      if (!found[agent]) {
        solution[agent] = path;
        found[agent] = true;
      }
    }
    current = current->parent.get();
  }
  return solution;
}

std::vector<Constraint> CBS::GetAllConstraints(const CTNode &node) const {
  auto constraints = std::vector<Constraint>{};
  const CTNode *current = &node;
  while (current != nullptr) {
    constraints.insert(constraints.end(), current->new_constraints.begin(),
                       current->new_constraints.end());
    current = current->parent.get();
  }
  return constraints;
}

CBS::ConstraintKey CBS::MakeKey(const std::vector<Constraint> &constraints,
                                int agent, int cost) {
  auto key = ConstraintKey{};
  for (const auto &constraint : constraints) {
    if (Restricts(constraint, agent)) key.push_back(Encode(constraint));
  }
  std::sort(key.begin(), key.end());
  key.push_back({-1, agent, cost, 0, 0, 0, 0});
  return key;
}

const MDD &CBS::GetMDD(int agent, const std::vector<Constraint> &constraints,
                       int cost) {
  auto key = MakeKey(constraints, agent, cost);
  auto &cache = mdd_cache_[agent];
  if (const auto it = cache.find(key); it != cache.end()) return it->second;
  return cache
      .try_emplace(std::move(key), *free_, *heuristics_[agent],
                   agents_[agent].start, agents_[agent].goal, constraints,
                   agent, cost)
      .first->second;
}

void CBS::FindConflicts(CTNode &node, const Solution &solution,
                        const std::vector<int> &replanned) const {
  const int num_agents = static_cast<int>(agents_.size());
  auto is_new = std::vector<bool>(num_agents, (node.parent == nullptr));
  for (const int agent : replanned) is_new[agent] = true;

  if (node.parent != nullptr) {
    auto inherit = [&is_new](const auto &from, auto &to) {
      for (const auto &c : from) {
        if (!is_new[c->agent1] && !is_new[c->agent2]) to.push_back(c);
      }
    };
    inherit(node.parent->conflicts, node.conflicts);
    inherit(node.parent->unknown, node.unknown);
  }
  for (int a1 = 0; a1 < num_agents; ++a1) {
    for (int a2 = a1 + 1; a2 < num_agents; ++a2) {
      if (!is_new[a1] && !is_new[a2]) continue;
      for (auto &c : graph::FindConflicts(solution[a1], solution[a2], a1, a2))
        node.unknown.push_back(std::make_shared<const Conflict>(std::move(c)));
    }
  }
}

void CBS::ClassifyConflicts(CTNode &node, const Solution &solution,
                            const std::vector<Constraint> &constraints) {
  const int num_agents = static_cast<int>(agents_.size());

  // An agent is forced through the conflict if it has already parked there,
  // or if its MDD is a singleton at the conflict (and before it, for edges).
  auto forced = [&](int agent, const Conflict &conflict) -> bool {
    const int timestep = conflict.timestep;
    const auto &path = solution[agent];
    if (timestep >= static_cast<int>(path.size())) return true;
    const auto &mdd =
        GetMDD(agent, constraints, static_cast<int>(path.size()) - 1);
    const bool is_edge =
        !conflict.constraints1.empty() &&
        std::holds_alternative<EdgeConstraint>(conflict.constraints1.front());
    if (is_edge)
      return mdd.IsSingleton(timestep) && mdd.IsSingleton(timestep - 1);
    return mdd.IsSingleton(timestep);
  };

  auto is_singleton = [&](int agent, int timestep) {
    const auto cost = static_cast<int>(solution[agent].size()) - 1;
    return GetMDD(agent, constraints, cost).IsSingleton(timestep);
  };
  const auto corridor = CorridorReasoning(*free_);

  for (const auto &conflict : node.unknown) {
    auto classified = std::make_shared<Conflict>(*conflict);
    if (options_.prioritize_conflicts) {
      const bool forced1 = forced(conflict->agent1, *conflict);
      const bool forced2 = forced(conflict->agent2, *conflict);
      if (forced1 && forced2)
        classified->priority = Conflict::Priority::kCardinal;
      else if (forced1 || forced2)
        classified->priority = Conflict::Priority::kSemi;
      else
        classified->priority = Conflict::Priority::kNon;
    }
    // upgrade to the strongest split that applies: corridor, then (target
    // conflicts stay as they are) rectangle, else as is
    if (options_.corridor_reasoning) {
      if (auto upgraded =
              corridor.Run(*classified, solution, constraints, is_singleton)) {
        upgraded->priority = classified->priority;
        node.conflicts.push_back(
            std::make_shared<Conflict>(std::move(*upgraded)));
        continue;
      }
    }
    // rectangles need both agents in transit at a non-cardinal vertex
    const int a1 = classified->agent1;
    const int a2 = classified->agent2;
    const int t = classified->timestep;
    if (options_.rectangle_reasoning &&
        classified->type == Conflict::Type::kStandard &&
        std::holds_alternative<VertexConstraint>(
            classified->constraints1.front()) &&
        classified->priority != Conflict::Priority::kCardinal &&
        t < static_cast<int>(solution[a1].size()) &&
        t < static_cast<int>(solution[a2].size())) {
      const auto &mdd1 = GetMDD(a1, constraints,
                                static_cast<int>(solution[a1].size()) - 1);
      const auto &mdd2 = GetMDD(a2, constraints,
                                static_cast<int>(solution[a2].size()) - 1);
      if (auto rectangle =
              FindRectangleConflict(solution, t, a1, a2, mdd1, mdd2)) {
        node.conflicts.push_back(
            std::make_shared<Conflict>(std::move(*rectangle)));
        continue;
      }
    }
    node.conflicts.push_back(std::move(classified));
  }
  node.unknown.clear();

  // CBS branches on one conflict, so keep only the best one per agent pair.
  auto best = std::unordered_map<int, std::size_t>{};
  auto kept = std::vector<std::shared_ptr<const Conflict>>{};
  for (const auto &conflict : node.conflicts) {
    const auto [it, inserted] =
        best.try_emplace(PairIndex(*conflict, num_agents), kept.size());
    if (inserted)
      kept.push_back(conflict);
    else if (*kept[it->second] < *conflict)
      kept[it->second] = conflict;
  }
  node.conflicts = std::move(kept);
  node.tie_breaking = static_cast<int>(node.conflicts.size());
}

std::shared_ptr<const Conflict> CBS::ChooseConflict(const CTNode &node) const {
  const auto &conflicts = node.conflicts.empty() ? node.unknown : node.conflicts;
  auto best = conflicts.front();
  for (const auto &conflict : conflicts) {
    if (*best < *conflict) best = conflict;
  }
  return best;
}

bool CBS::Dependent(int a1, int a2, const Solution &solution,
                    const std::vector<Constraint> &constraints) {
  const auto &mdd1 =
      GetMDD(a1, constraints, static_cast<int>(solution[a1].size()) - 1);
  const auto &mdd2 =
      GetMDD(a2, constraints, static_cast<int>(solution[a2].size()) - 1);
  return !SyncMDDs(mdd1, mdd2);
}

int CBS::Solve2Agents(int a1, int a2, const Solution &solution,
                      const std::vector<Constraint> &constraints,
                      bool dependent, Clock::time_point deadline) {
  auto options = options_;
  options.heuristic = HeuristicType::kCG;
  options.bypass = false;
  options.node_limit = kSubProblemNodeLimit;
  CBS sub(*this, a1, a2, ToSubProblem(constraints, a1, a2),
          {solution[a1], solution[a2]}, options);

  const int root_g = GetSumOfCosts({solution[a1], solution[a2]});
  const auto result = sub.Solve(deadline, root_g + (dependent ? 1 : 0));
  if (result.lower_bound == kUnsolvable) return kUnsolvable;
  // on a node or time out, the bound the sub-search proved is still admissible
  return result.lower_bound - root_g;
}

bool CBS::ComputeInformedHeuristic(CTNode &node, const Solution &solution,
                           const std::vector<Constraint> &constraints,
                           Clock::time_point deadline) {
  node.h_computed = true;
  if (options_.heuristic == HeuristicType::kZero) return true;

  const int num_agents = static_cast<int>(agents_.size());
  auto graph = std::vector<int>(num_agents * num_agents, 0);
  for (const auto &conflict : node.conflicts) {
    // out of time: a cover of the edges found so far is still a lower bound
    if (Clock::now() >= deadline) break;
    const int a1 = std::min(conflict->agent1, conflict->agent2);
    const int a2 = std::max(conflict->agent1, conflict->agent2);
    const int idx = a1 * num_agents + a2;
    const bool cardinal = (conflict->priority == Conflict::Priority::kCardinal);

    int weight = 0;
    if (options_.heuristic == HeuristicType::kCG) {
      weight = cardinal ? 1 : 0;
    } else if (const auto it = node.conflict_graph.find(idx);
               it != node.conflict_graph.end()) {
      weight = it->second;
    } else if (options_.heuristic == HeuristicType::kDG && cardinal) {
      weight = 1;
    } else {
      auto key = MakeKey(constraints, a1,
                         static_cast<int>(solution[a1].size()) - 1);
      const auto key2 = MakeKey(constraints, a2,
                                static_cast<int>(solution[a2].size()) - 1);
      key.insert(key.end(), key2.begin(), key2.end());
      if (const auto it = pair_cache_.find(key); it != pair_cache_.end()) {
        weight = it->second;
      } else {
        const bool dependent =
            cardinal || Dependent(a1, a2, solution, constraints);
        if (options_.heuristic == HeuristicType::kDG)
          weight = dependent ? 1 : 0;
        else
          weight = dependent ? Solve2Agents(a1, a2, solution, constraints,
                                            dependent, deadline)
                             : 0;
        pair_cache_.emplace(std::move(key), weight);
      }
    }
    if (weight == kUnsolvable) return false;  // this pair can never be solved
    if (options_.heuristic != HeuristicType::kCG)
      node.conflict_graph[idx] = weight;
    graph[a1 * num_agents + a2] = weight;
    graph[a2 * num_agents + a1] = weight;
  }

  const int cover = (options_.heuristic == HeuristicType::kWDG)
                        ? MinimumWeightedVertexCover(graph, num_agents)
                        : MinimumVertexCover(graph, num_agents);
  node.h = std::max(node.h, cover);
  return true;
}

std::vector<int> CBS::AgentsToReplan(
    const Solution &parent_solution,
    const std::vector<Constraint> &new_constraints) const {
  if (new_constraints.empty()) return {};
  const auto &front = new_constraints.front();
  auto agents = std::vector<int>{};

  if (const auto *leq = std::get_if<LeqLengthConstraint>(&front)) {
    // a corridor-target split also constrains a second agent
    for (auto it = std::next(new_constraints.begin());
         it != new_constraints.end(); ++it)
      agents.push_back(GetAgent(*it));
    for (int agent = 0; agent < static_cast<int>(agents_.size()); ++agent) {
      if (agent == leq->agent) continue;
      if (std::find(agents.begin(), agents.end(), agent) != agents.end())
        continue;
      const auto &path = parent_solution[agent];
      for (int t = leq->t; t < static_cast<int>(path.size()); ++t) {
        if (path[t] == leq->goal) {
          agents.push_back(agent);
          break;
        }
      }
      if (!path.empty() && (static_cast<int>(path.size()) - 1 < leq->t) &&
          (path.back() == leq->goal)) {
        agents.push_back(agent);
      }
    }
  } else {
    agents.push_back(GetAgent(front));
  }
  return agents;
}

std::shared_ptr<CBS::CTNode> CBS::GenerateChild(
    const std::shared_ptr<CTNode> &parent, const Solution &parent_solution,
    const std::vector<Constraint> &new_constraints) {
  auto child = std::make_shared<CTNode>();
  child->parent = parent;
  child->new_constraints = new_constraints;
  child->depth = parent->depth + 1;

  const auto constraints = GetAllConstraints(*child);
  auto solution = parent_solution;
  const auto to_replan = AgentsToReplan(parent_solution, new_constraints);
  for (const auto agent : to_replan) {
    auto path = PlanAgent(agent, constraints, solution);
    if (path.empty()) return nullptr;
    solution[agent] = path;
    child->new_paths.emplace_back(agent, std::move(path));
  }
  child->g = GetSumOfCosts(solution);
  // pathmax: f never decreases down the tree
  child->h = std::max(0, parent->g + parent->h - child->g);

  FindConflicts(*child, solution, to_replan);
  const int num_agents = static_cast<int>(agents_.size());
  child->tie_breaking =
      CountConflictingPairs(child->conflicts, child->unknown, num_agents);

  // edges between agents that kept their paths are still valid lower bounds
  for (const auto &[idx, weight] : parent->conflict_graph) {
    const bool replanned =
        std::any_of(to_replan.begin(), to_replan.end(), [&](int agent) {
          return (idx / num_agents == agent || idx % num_agents == agent);
        });
    if (!replanned) child->conflict_graph.emplace(idx, weight);
  }
  return child;
}

CBS::Result CBS::Solve(int time_limit_ms) {
  return Solve(Clock::now() + std::chrono::milliseconds(time_limit_ms), 0);
}

CBS::Result CBS::Solve(Clock::time_point deadline, int lower_bound) {
  auto result = Result{};
  result.lower_bound = lower_bound;
  const int num_agents = static_cast<int>(agents_.size());

  // Root: the given paths, or each agent planned on its own.
  auto root = std::make_shared<CTNode>();
  root->new_constraints = initial_constraints_;
  auto solution = initial_paths_;
  if (solution.empty()) {
    solution.resize(num_agents);
    for (int i = 0; i < num_agents; ++i) {
      solution[i] = PlanAgent(i, root->new_constraints, solution);
      if (solution[i].empty()) {
        result.lower_bound = kUnsolvable;
        return result;
      }
    }
  }
  for (int i = 0; i < num_agents; ++i) root->new_paths.emplace_back(i, solution[i]);
  root->g = GetSumOfCosts(solution);
  auto all_agents = std::vector<int>(num_agents);
  std::iota(all_agents.begin(), all_agents.end(), 0);
  FindConflicts(*root, solution, all_agents);
  root->tie_breaking =
      CountConflictingPairs(root->conflicts, root->unknown, num_agents);

  auto cmp = [](const std::shared_ptr<CTNode> &a,
                const std::shared_ptr<CTNode> &b) {
    if (a->g + a->h != b->g + b->h) return (a->g + a->h > b->g + b->h);
    if (a->tie_breaking != b->tie_breaking)
      return (a->tie_breaking > b->tie_breaking);
    return (a->depth < b->depth);
  };
  auto open =
      std::priority_queue<std::shared_ptr<CTNode>,
                          std::vector<std::shared_ptr<CTNode>>, decltype(cmp)>{
          cmp};
  open.push(root);
  result.generated = 1;

  while (!open.empty()) {
    if (Clock::now() >= deadline || result.expanded >= options_.node_limit) {
      const auto &top = *open.top();
      result.lower_bound = std::max(result.lower_bound, top.g + top.h);
      return result;
    }

    auto node = open.top();
    open.pop();
    solution = GetSolution(*node);
    const auto constraints = GetAllConstraints(*node);

    // Lazy heuristic: the first pop only classifies conflicts and computes h.
    if (!node->h_computed && !(node->conflicts.empty() && node->unknown.empty())) {
      ClassifyConflicts(*node, solution, constraints);
      if (ComputeInformedHeuristic(*node, solution, constraints, deadline))
        open.push(node);
      continue;
    }

    ++result.expanded;
    // Normally runs once; a bypass resolves the conflict without branching,
    // so the same node is expanded again.
    auto bypassed = true;
    while (bypassed) {
      bypassed = false;
      if (node->conflicts.empty() && node->unknown.empty()) {
        result.solution = std::move(solution);
        result.cost = node->g;
        result.lower_bound = node->g;
        result.makespan = GetMakespan(result.solution);
        result.solved = true;
        return result;
      }

      const auto conflict = ChooseConflict(*node);
      std::shared_ptr<CTNode> children[2];
      for (int side = 0; side < 2 && !bypassed; ++side) {
        const auto &new_constraints =
            (side == 0) ? conflict->constraints1 : conflict->constraints2;
        auto child = GenerateChild(node, solution, new_constraints);
        if (!child) continue;
        // Bypass: same cost, fewer conflicts, so adopt the child's paths.
        if (options_.bypass && child->g == node->g &&
            child->tie_breaking < node->tie_breaking &&
            (side == 0 || children[0])) {
          for (auto &[agent, path] : child->new_paths) {
            auto it = std::find_if(
                node->new_paths.begin(), node->new_paths.end(),
                [agent = agent](const auto &p) { return p.first == agent; });
            if (it != node->new_paths.end())
              it->second = std::move(path);
            else
              node->new_paths.emplace_back(agent, std::move(path));
          }
          node->conflicts = std::move(child->conflicts);
          node->unknown = std::move(child->unknown);
          solution = GetSolution(*node);
          ClassifyConflicts(*node, solution, constraints);
          bypassed = true;
        } else {
          children[side] = std::move(child);
        }
      }
      if (!bypassed) {
        for (auto &child : children) {
          if (!child) continue;
          open.push(std::move(child));
          ++result.generated;
        }
      }
    }
    // the children have copied what they need
    node->conflicts.clear();
    node->unknown.clear();
    node->conflict_graph.clear();
  }
  result.lower_bound = kUnsolvable;
  return result;
}

}  // namespace pllee4::graph
