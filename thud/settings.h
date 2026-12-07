/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#pragma once

/****************************************************************************
 * Settings
 *
 * Solver settings of a World. The defaults suit most games, and turning one
 * off helps to isolate a problem in a simulation.
 *
 *  Example:
 *
 *    thud::World<> world({ 0.0f, -10.0f });
 *    world.settings.iterations = 5;
 *
 ****************************************************************************/

namespace thud {

/**
 * @brief Solver settings of a World
 */
struct Settings
{
    // solver passes per step, where more passes stack better and cost more
    int iterations{ 10 };
    // clamp the total impulse of a step, rather than each pass
    bool accumulate_impulses{ true };
    // start from the impulses of the last step
    bool warm_starting{ true };
    // push apart bodies that overlap, and pull together joints that drift
    bool position_correction{ true };
};

} // namespace thud
