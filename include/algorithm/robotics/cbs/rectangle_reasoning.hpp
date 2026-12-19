/*
 * rectangle_reasoning.hpp
 *
 * Created on: Dec 11, 2026 00:30
 * Description: Rectangle symmetry reasoning for CBS (Li et al., AAAI 2019),
 * the RM strategy of CBSH2 / CBSH2-RTC. Two agents crossing an open region
 * diagonally in the same general direction have exponentially many pairs
 * of shortest paths, and every pair collides somewhere inside the
 * rectangle the two share. A vertex split removes one collision at a time;
 * instead each child gets a barrier: one agent may not reach the
 * rectangle's far edge at any of the times it could get there.
 *
 * RM works on path segments between MDD singletons and only blocks the
 * cells the agent's MDD actually uses ("modified" barriers), so the region
 * need not be obstacle-free.
 *
 * Copyright (c) 2026 Pin Loon Lee (pllee4)
 */

#pragma once

#include <optional>
#include <vector>

#include "algorithm/robotics/cbs/conflict.hpp"
#include "algorithm/robotics/cbs/mdd.hpp"
#include "algorithm/robotics/shared_type/constraint.hpp"
#include "algorithm/robotics/shared_type/data_type.hpp"

namespace pllee4::graph {

/**
 * @brief Upgrades a vertex conflict to a rectangle conflict, if it is one.
 *
 * Tries every pair of path segments through the conflict that start and
 * end on MDD singletons and are Manhattan-optimal, and keeps the most
 * cardinal (then the largest) rectangle whose barriers block both current
 * paths.
 *
 * @param solution Current paths.
 * @param timestep When the agents collide; both must still be in transit.
 * @param a1 First agent.
 * @param a2 Second agent.
 * @param mdd1 MDD of `a1` at its current cost.
 * @param mdd2 MDD of `a2` at its current cost.
 * @return The rectangle conflict with its priority set, or std::nullopt.
 */
[[nodiscard]] std::optional<Conflict> FindRectangleConflict(
    const Solution &solution, int timestep, int a1, int a2, const MDD &mdd1,
    const MDD &mdd2);

}  // namespace pllee4::graph
