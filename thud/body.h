/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

/*
 * Derived from box2d-lite:
 *
 * Copyright (c) 2006-2007 Erin Catto http://www.gphysics.com
 *
 * Permission to use, copy, modify, distribute and sell this software
 * and its documentation for any purpose is hereby granted without fee,
 * provided that the above copyright notice appear in all copies.
 * Erin Catto makes no representations about the suitability
 * of this software for any purpose.
 * It is provided "as is" without express or implied warranty.
 */

#pragma once

#include <cfloat>      // for FLT_MAX
#include <thud/math.h> // for Vec2

/****************************************************************************
 * Body
 *
 * A rigid box. A body without a mass is immovable, which suits floors and
 * walls. Each step moves a body from its forces:
 *
 *   velocity         += dt * (gravity + inv_mass * force)
 *   angular_velocity += dt * inv_i * torque
 *   position         += dt * velocity
 *   rotation         += dt * angular_velocity
 *
 *  Example:
 *
 *    thud::Body floor({ 10.0f, 1.0f });    // immovable
 *    thud::Body box({ 1.0f, 1.0f }, 2.0f); // 2 kg
 *    box.position = { 0.0f, 3.0f };
 *
 *    box.velocity = { 3.0f, 0.0f }; // at once, such as a jump
 *    box.add_force({ 5.0f, 0.0f }); // for one step, such as a thruster
 *
 ****************************************************************************/

namespace thud {

inline constexpr float k_immovable = FLT_MAX;

/**
 * @brief Width, height, and mass of a box, with the inverses the solver needs
 *
 *   { 1.0, 1.0 }       { 2.0, 0.5 }
 *   +----------+       +--------------------+
 *   |  1 x 1   |       |      2 x 0.5       |
 *   |          |       +--------------------+
 *   +----------+
 *
 * The solver multiplies by the inverse of mass and inertia, where an inverse
 * of 0 is an immovable box that no force will change.
 *
 * Note: a mass of 0 or less is also immovable
 */
class Shape
{
  public:
    constexpr Shape() = default;
    // cppcheck-suppress noExplicitConstructor
    constexpr Shape(Vec2 const& width, float mass = k_immovable)
        : width_(width)
    {
        if (not(mass > 0.0f and mass < k_immovable))
            return;
        // moment of inertia, the resistance to spinning
        float inertia = mass * (width.x * width.x + width.y * width.y) / 12.0f;
        mass_ = mass;
        inv_mass_ = 1.0f / mass;
        inv_i_ = inertia > 0.0f ? 1.0f / inertia : 0.0f;
    }

  public:
    constexpr Vec2 const& width() const { return width_; }
    constexpr float mass() const { return mass_; }
    constexpr float inv_mass() const { return inv_mass_; }
    constexpr float inv_i() const { return inv_i_; }

  private:
    Vec2 width_{ 1.0f, 1.0f };
    float mass_{ k_immovable };
    float inv_mass_{ 0.0f };
    float inv_i_{ 0.0f };
};

/**
 * @brief Rigid box
 */
struct Body
{
    constexpr Body() = default;
    constexpr explicit Body(Vec2 const& width, float mass = k_immovable)
        : shape(width, mass)
    {
    }

    /**
     * @brief Push the body for one step
     */
    constexpr void add_force(Vec2 const& f) { force += f; }

    Shape shape;

    // center of the box, in world units
    Vec2 position;
    // radians, counter-clockwise
    float rotation{ 0.0f };

    // world units per second
    Vec2 velocity;
    // radians per second, counter-clockwise
    float angular_velocity{ 0.0f };

    // total push this step, cleared by the step
    Vec2 force;
    float torque{ 0.0f };

    // 0 is ice, and 1 is rough
    float friction{ 0.2f };

    // overlaps other bodies without pushing them, such as a pickup
    bool is_sensor{ false };
    // moves by its velocity only, such as a bullet
    bool is_kinematic{ false };
};

} // namespace thud
