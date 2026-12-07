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

#include <cmath>           // for sqrt
#include <functional>      // for less
#include <thud/body.h>     // for Body
#include <thud/collide.h>  // for Contacts, Contact, collide
#include <thud/math.h>     // for Vec2, dot, cross, clamp, max_val, min_val
#include <thud/settings.h> // for Settings

/****************************************************************************
 * Arbiter
 *
 * The contact between two bodies. Each step, the solver applies impulses at
 * the contact points until the bodies no longer approach each other:
 *
 *   pn >= 0                 bodies push, and never pull
 *   |pt| <= friction * pn   friction is limited by the push
 *
 *  Example:
 *
 *    world.step(1.0f / 60.0f);
 *
 *    for (auto const& arbiter : world.arbiters)
 *        if (arbiter.body1 == &player or arbiter.body2 == &player)
 *            hit();
 *
 ****************************************************************************/

namespace thud {

/**
 * @brief Two bodies in order, since (a, b) and (b, a) are the same contact
 */
struct Body_Pair
{
    Body* body1{ nullptr };
    Body* body2{ nullptr };
};

/**
 * @brief Create a pair from two bodies
 */
inline Body_Pair make_body_pair(Body& a, Body& b)
{
    if (std::less<Body*>{}(&b, &a))
        return { &b, &a };
    return { &a, &b };
}

/**
 * @brief Contact between two bodies, with up to two contact points
 */
struct Arbiter
{
    Body* body1{ nullptr };
    Body* body2{ nullptr };

    Contacts contacts;
    int num_contacts{ 0 };

    // geometric mean of the friction of each body
    float friction{ 0.0f };
};

/**
 * @brief Check if an arbiter is sorted before a pair of bodies
 */
inline bool operator<(Arbiter const& arbiter, Body_Pair const& pair)
{
    std::less<Body const*> less{};
    if (arbiter.body1 != pair.body1)
        return less(arbiter.body1, pair.body1);
    return less(arbiter.body2, pair.body2);
}

/**
 * @brief Create an arbiter with the contact points and friction of two bodies
 */
inline Arbiter make_arbiter(Body_Pair const& pair)
{
    Arbiter arbiter;
    arbiter.body1 = pair.body1;
    arbiter.body2 = pair.body2;
    arbiter.num_contacts = collide(arbiter.contacts, *pair.body1, *pair.body2);
    arbiter.friction = std::sqrt(pair.body1->friction * pair.body2->friction);
    return arbiter;
}

/**
 * @brief Replace the contact points of an arbiter, and keep the impulses of
 * each point with the same feature
 *
 *   last step:  [ feature = e1 ][ feature = e3 ]
 *   this step:  [ feature = e1 ][ feature = e2 ]
 *
 *   e1 keeps its impulses, and e2 starts at 0
 *
 * Note: this is warm starting, where the solver begins from the last answer and
 * stacked boxes stay still
 */
inline void update_contacts(Arbiter& arbiter,
    Settings const& settings,
    Contacts const& new_contacts,
    int num_new_contacts)
{
    Contacts merged = new_contacts;

    if (settings.warm_starting)
        for (int i = 0; i < num_new_contacts; ++i)
            for (int j = 0; j < arbiter.num_contacts; ++j)
                if (merged[i].feature == arbiter.contacts[j].feature) {
                    merged[i].pn = arbiter.contacts[j].pn;
                    merged[i].pt = arbiter.contacts[j].pt;
                    break;
                }

    arbiter.contacts = merged;
    arbiter.num_contacts = num_new_contacts;
}

namespace detail {

/**
 * @brief Apply an impulse to two bodies in opposite directions, at an offset
 * from each center
 */
constexpr void apply_impulse_to_bodies(Body& body1,
    Body& body2,
    Vec2 const& r1,
    Vec2 const& r2,
    Vec2 const& impulse)
{
    body1.velocity -= body1.inv_mass * impulse;
    body1.angular_velocity -= body1.inv_i * cross(r1, impulse);
    body2.velocity += body2.inv_mass * impulse;
    body2.angular_velocity += body2.inv_i * cross(r2, impulse);
}

/**
 * @brief Get the velocity of the second body relative to the first, at an
 * offset from each center
 */
constexpr Vec2 get_relative_velocity(Body const& body1,
    Body const& body2,
    Vec2 const& r1,
    Vec2 const& r2)
{
    return body2.velocity + cross(body2.angular_velocity, r2) - body1.velocity -
           cross(body1.angular_velocity, r1);
}

/**
 * @brief Get the mass two bodies resist an impulse with along a direction
 *
 * An impulse far from a center also spins the body, which lowers the mass:
 *
 *   1 / (inv_mass1 + inv_mass2 + inv_i * (|r|^2 - (r . direction)^2))
 */
constexpr float get_effective_mass(Body const& body1,
    Body const& body2,
    Vec2 const& r1,
    Vec2 const& r2,
    Vec2 const& direction)
{
    float rd1 = dot(r1, direction);
    float rd2 = dot(r2, direction);
    float k = body1.inv_mass + body2.inv_mass;
    k += body1.inv_i * (dot(r1, r1) - rd1 * rd1) +
         body2.inv_i * (dot(r2, r2) - rd2 * rd2);
    return 1.0f / k;
}

} // namespace detail

/**
 * @brief Prepare an arbiter for the solver, and apply the impulses kept from
 * the last step
 *
 *   bias = -0.2 * inv_dt * min(0, separation + 0.01)
 *
 * Note: an overlap of 0.01 is allowed, which keeps resting bodies still
 */
inline void pre_step(Arbiter& arbiter, Settings const& settings, float inv_dt)
{
    constexpr float k_allowed_penetration = 0.01f;
    float bias_factor = settings.position_correction ? 0.2f : 0.0f;

    Body& body1 = *arbiter.body1;
    Body& body2 = *arbiter.body2;

    for (int i = 0; i < arbiter.num_contacts; ++i) {
        Contact& c = arbiter.contacts[i];

        Vec2 r1 = c.position - body1.position;
        Vec2 r2 = c.position - body2.position;
        Vec2 tangent = cross(c.normal, 1.0f);

        c.mass_normal =
            detail::get_effective_mass(body1, body2, r1, r2, c.normal);
        c.mass_tangent =
            detail::get_effective_mass(body1, body2, r1, r2, tangent);
        c.bias = -bias_factor * inv_dt *
                 min_val(0.0f, c.separation + k_allowed_penetration);

        if (settings.accumulate_impulses)
            detail::apply_impulse_to_bodies(
                body1, body2, r1, r2, c.pn * c.normal + c.pt * tangent);
    }
}

/**
 * @brief Apply one solver pass to an arbiter, its normal impulses and friction
 */
inline void apply_impulse(Arbiter& arbiter, Settings const& settings)
{
    Body& body1 = *arbiter.body1;
    Body& body2 = *arbiter.body2;

    for (int i = 0; i < arbiter.num_contacts; ++i) {
        Contact& c = arbiter.contacts[i];
        Vec2 r1 = c.position - body1.position;
        Vec2 r2 = c.position - body2.position;

        // normal impulse
        Vec2 dv = detail::get_relative_velocity(body1, body2, r1, r2);
        float d_pn = c.mass_normal * (-dot(dv, c.normal) + c.bias);

        if (settings.accumulate_impulses) {
            float old_pn = c.pn;
            c.pn = max_val(old_pn + d_pn, 0.0f);
            d_pn = c.pn - old_pn;
        } else {
            d_pn = max_val(d_pn, 0.0f);
        }

        detail::apply_impulse_to_bodies(body1, body2, r1, r2, d_pn * c.normal);

        // friction impulse
        Vec2 tangent = cross(c.normal, 1.0f);
        dv = detail::get_relative_velocity(body1, body2, r1, r2);
        float d_pt = c.mass_tangent * (-dot(dv, tangent));

        if (settings.accumulate_impulses) {
            float max_pt = arbiter.friction * c.pn;
            float old_pt = c.pt;
            c.pt = clamp(old_pt + d_pt, -max_pt, max_pt);
            d_pt = c.pt - old_pt;
        } else {
            float max_pt = arbiter.friction * d_pn;
            d_pt = clamp(d_pt, -max_pt, max_pt);
        }

        detail::apply_impulse_to_bodies(body1, body2, r1, r2, d_pt * tangent);
    }
}

} // namespace thud
