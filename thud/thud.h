/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#pragma once

#include <thud/arbiter.h>       // IWYU pragma: export
#include <thud/body.h>          // IWYU pragma: export
#include <thud/collide.h>       // IWYU pragma: export
#include <thud/joint.h>         // IWYU pragma: export
#include <thud/math.h>          // IWYU pragma: export
#include <thud/settings.h>      // IWYU pragma: export
#include <thud/static_vector.h> // IWYU pragma: export
#include <thud/world.h>         // IWYU pragma: export

/****************************************************************************
 * thud
 *
 * A 2D physics engine for microcontrollers, derived from box2d-lite. It is
 * header-only, supports C++17 and later, and never allocates memory.
 *
 *  Example:
 *
 *    thud::World<> world({ 0.0f, -10.0f });
 *
 *    thud::Body floor;
 *    floor.width = { 10.0f, 1.0f };
 *
 *    thud::Body box;
 *    box.set_motion({ 1.0f, 1.0f }, 2.0f);
 *    box.position = { 0.0f, 3.0f };
 *
 *    world.add(floor);
 *    world.add(box);
 *
 *    for (int i = 0; i < 120; i++)
 *        world.step(1.0f / 60.0f);
 *
 *  Becomes:
 *
 *    box.position.y // 0.99, at rest on the floor
 *
 ****************************************************************************/
