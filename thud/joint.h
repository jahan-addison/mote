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

#include <thud/arbiter.h>  // for apply_impulse_to_bodies, get_relative_velocity
#include <thud/body.h>     // for Body
#include <thud/math.h>     // for Mat22, Vec2
#include <thud/settings.h> // for Settings

/****************************************************************************
 * Joint
 *
 * A pin through two bodies, which can swing around it but not drift apart. The
 * anchor is kept relative to each body, so it follows them as they rotate.
 *
 *  Example:
 *
 *    thud::Joint pin;
 *    pin.set(ceiling, lamp, { 0.0f, 1.0f }); // pinned at (0, 1)
 *    world.add(pin);
 *
 *    pin.softness = 0.01f; // some give, like a spring
 *
 ****************************************************************************/

namespace thud {

/**
 * @brief Pin that holds two bodies together at an anchor
 */
struct Joint
{
    /**
     * @brief Pin two bodies together at an anchor in the world
     */
    void set(Body& b1, Body& b2, Vec2 const& anchor)
    {
        body1 = &b1;
        body2 = &b2;

        local_anchor1 = Mat22(b1.rotation).transpose() * (anchor - b1.position);
        local_anchor2 = Mat22(b2.rotation).transpose() * (anchor - b2.position);

        P.set(0.0f, 0.0f);

        softness = 0.0f;
        bias_factor = 0.2f;
    }

    Body* body1{ nullptr };
    Body* body2{ nullptr };

    // anchor from the center of each body, in the body's frame
    Vec2 local_anchor1;
    Vec2 local_anchor2;

    // anchor from the center of each body, in the world
    Vec2 r1;
    Vec2 r2;

    // effective mass, the inverse of K
    Mat22 M;
    // velocity that resolves the drift
    Vec2 bias;
    // total impulse
    Vec2 P;

    // how much drift is corrected each step, from 0 to 1
    float bias_factor{ 0.2f };
    // 0 is rigid, and higher has more give
    float softness{ 0.0f };
};

/**
 * @brief Prepare a joint for the solver, and apply the impulse kept from the
 * last step
 *
 *   K = [ m1 + m2    0    ] + i1 * [  r1.y * r1.y  -r1.x * r1.y ] + the same
 *       [    0    m1 + m2 ]        [ -r1.x * r1.y   r1.x * r1.x ]   for r2
 *
 * where m and i are the inverse mass and inverse inertia of each body.
 */
inline void pre_step(Joint& joint, Settings const& settings, float inv_dt)
{
    Body& body1 = *joint.body1;
    Body& body2 = *joint.body2;

    joint.r1 = Mat22(body1.rotation) * joint.local_anchor1;
    joint.r2 = Mat22(body2.rotation) * joint.local_anchor2;
    Vec2 const& r1 = joint.r1;
    Vec2 const& r2 = joint.r2;

    float inv_mass = body1.shape.inv_mass() + body2.shape.inv_mass();
    Mat22 K1({ inv_mass, 0.0f }, { 0.0f, inv_mass });
    Mat22 K2({ body1.shape.inv_i() * r1.y * r1.y,
                 -body1.shape.inv_i() * r1.x * r1.y },
        { -body1.shape.inv_i() * r1.x * r1.y,
            body1.shape.inv_i() * r1.x * r1.x });
    Mat22 K3({ body2.shape.inv_i() * r2.y * r2.y,
                 -body2.shape.inv_i() * r2.x * r2.y },
        { -body2.shape.inv_i() * r2.x * r2.y,
            body2.shape.inv_i() * r2.x * r2.x });

    Mat22 K = K1 + K2 + K3;
    K.col1.x += joint.softness;
    K.col2.y += joint.softness;

    joint.M = K.invert();

    if (settings.position_correction) {
        Vec2 p1 = body1.position + r1;
        Vec2 p2 = body2.position + r2;
        joint.bias = -joint.bias_factor * inv_dt * (p2 - p1);
    } else {
        joint.bias.set(0.0f, 0.0f);
    }

    if (settings.warm_starting)
        detail::apply_impulse_to_bodies(body1, body2, r1, r2, joint.P);
    else
        joint.P.set(0.0f, 0.0f);
}

/**
 * @brief Apply one solver pass to a joint
 *
 *   impulse = M * (bias - relative velocity - softness * P)
 */
inline void apply_impulse(Joint& joint)
{
    Body& body1 = *joint.body1;
    Body& body2 = *joint.body2;

    Vec2 dv = detail::get_relative_velocity(body1, body2, joint.r1, joint.r2);
    Vec2 impulse = joint.M * (joint.bias - dv - joint.softness * joint.P);

    detail::apply_impulse_to_bodies(body1, body2, joint.r1, joint.r2, impulse);

    joint.P += impulse;
}

} // namespace thud
