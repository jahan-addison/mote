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
 * A rigid box. A body is immovable until `set_motion` gives it a mass, which
 * suits floors and walls. Each step moves a body from its forces:
 *
 *   velocity         += dt * (gravity + inv_mass * force)
 *   angular_velocity += dt * inv_i * torque
 *   position         += dt * velocity
 *   rotation         += dt * angular_velocity
 *
 *  Example:
 *
 *    thud::Body box;
 *    box.set_motion({ 1.0f, 1.0f }, 10.0f); // 1x1, 10 kg
 *    box.position = { 0.0f, 3.0f };
 *
 *    box.velocity = { 3.0f, 0.0f }; // at once, such as a jump
 *    box.add_force({ 5.0f, 0.0f }); // for one step, such as a thruster
 *
 ****************************************************************************/

namespace thud {

/**
 * @brief Rigid box
 *
 * The solver multiplies by the inverse of mass and inertia, where an inverse
 * of 0 is an immovable body that no force will change.
 */
struct Body
{
    /**
     * @brief Set the width, height, and mass of the body, and reset its motion
     *
     *   w = { 1.0, 1.0 }       w = { 2.0, 0.5 }
     *   +----------+           +--------------------+
     *   |  1 x 1   |           |      2 x 0.5       |
     *   |          |           +--------------------+
     *   +----------+
     *
     * Note: a mass of FLT_MAX is an immovable body
     */
    void set_motion(Vec2 const& w, float m)
    {
        position.set(0.0f, 0.0f);
        rotation = 0.0f;
        velocity.set(0.0f, 0.0f);
        angular_velocity = 0.0f;
        force.set(0.0f, 0.0f);
        torque = 0.0f;
        friction = 0.2f;
        width = w;
        mass = m;
        set_motion();
    }

    /**
     * @brief Compute the inertia and inverses from the body's width and mass
     */
    Body& set_motion()
    {
        if (mass < FLT_MAX) {
            inv_mass = 1.0f / mass;
            I = mass * (width.x * width.x + width.y * width.y) / 12.0f;
            inv_i = 1.0f / I;
        } else {
            inv_mass = 0.0f;
            I = FLT_MAX;
            inv_i = 0.0f;
        }
        return *this;
    }

    /**
     * @brief Push the body for one step
     */
    constexpr void add_force(Vec2 const& f) { force += f; }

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

    // full width and height
    Vec2 width{ 1.0f, 1.0f };
    // 0 is ice, and 1 is rough
    float friction{ 0.2f };

    float mass{ FLT_MAX };
    float inv_mass{ 0.0f };
    // moment of inertia, the resistance to spinning
    float I{ FLT_MAX };
    float inv_i{ 0.0f };

    // overlaps other bodies without pushing them, such as a pickup
    bool is_sensor{ false };
    // moves by its velocity only, such as a bullet
    bool is_kinematic{ false };
};

} // namespace thud
