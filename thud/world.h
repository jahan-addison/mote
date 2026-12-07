/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

/*
 * Derived from box2d-lite:
 *
 * Copyright (c) 2006-2009 Erin Catto http://www.gphysics.com
 *
 * Permission to use, copy, modify, distribute and sell this software
 * and its documentation for any purpose is hereby granted without fee,
 * provided that the above copyright notice appear in all copies.
 * Erin Catto makes no representations about the suitability
 * of this software for any purpose.
 * It is provided "as is" without express or implied warranty.
 */

#pragma once

#include <algorithm>            // for find, lower_bound
#include <array>                // for array
#include <cmath>                // for cos, fabs, sin
#include <cstddef>              // for size_t
#include <thud/arbiter.h>       // for Arbiter, Body_Pair, make_arbiter
#include <thud/body.h>          // for Body
#include <thud/joint.h>         // for Joint, apply_impulse, pre_step
#include <thud/math.h>          // for Vec2
#include <thud/settings.h>      // for Settings
#include <thud/static_vector.h> // for Static_Vector

/****************************************************************************
 * World
 *
 * The bodies, joints, and contacts of a simulation. A world refers to the
 * bodies and joints added to it, so they must outlive the world.
 *
 * Each step finds the bodies that touch, adds gravity and forces to their
 * velocity, corrects the velocity with the solver, and moves them.
 *
 *  Example:
 *
 *    // up to 8 bodies, 2 joints, and 16 contacts
 *    thud::World<8, 2, 16> world({ 0.0f, -10.0f });
 *
 *    world.add(floor);
 *    world.add(box);
 *    world.step(1.0f / 60.0f);
 *
 *    world.arbiters.empty(); // false once the box lands
 *
 ****************************************************************************/

namespace thud {

namespace detail {

/**
 * @brief Get the half-extents of the axis-aligned box around a body
 */
inline Vec2 get_extents(Body const& body)
{
    Vec2 h = 0.5f * body.width;
    if (body.rotation == 0.0f)
        return h;
    float c = std::fabs(std::cos(body.rotation));
    float s = std::fabs(std::sin(body.rotation));
    return { h.x * c + h.y * s, h.x * s + h.y * c };
}

/**
 * @brief Add gravity and the forces of a body to its velocity
 */
constexpr void integrate_forces(Body& body, Vec2 const& gravity, float dt)
{
    if (body.inv_mass == 0.0f)
        return;
    body.velocity += dt * (gravity + body.inv_mass * body.force);
    body.angular_velocity += dt * body.inv_i * body.torque;
}

/**
 * @brief Move a body by its velocity, and clear its forces
 */
constexpr void integrate_velocity(Body& body, float dt)
{
    if (body.inv_mass == 0.0f and not body.is_kinematic)
        return;
    body.position += dt * body.velocity;
    body.rotation += dt * body.angular_velocity;
    body.force.set(0.0f, 0.0f);
    body.torque = 0.0f;
}

/**
 * @brief Check if a body is immovable and solid, such as a wall
 */
constexpr bool is_static(Body const& body)
{
    return body.inv_mass == 0.0f and not body.is_sensor and
           not body.is_kinematic;
}

/**
 * @brief Check if the solver can push a body of an arbiter
 */
constexpr bool is_solvable(Arbiter const& arbiter)
{
    Body const& body1 = *arbiter.body1;
    Body const& body2 = *arbiter.body2;
    return not body1.is_sensor and not body2.is_sensor and
           (body1.inv_mass > 0.0f or body2.inv_mass > 0.0f);
}

} // namespace detail

/**
 * @brief Bodies, joints, and contacts of a simulation
 */
template<std::size_t Max_Bodies = 64,
    std::size_t Max_Joints = 32,
    std::size_t Max_Arbiters = 64>
class World
{
  public:
    explicit World(Vec2 const& gravity_, Settings const& settings_ = {})
        : gravity(gravity_)
        , settings(settings_)
    {
    }

  public:
    /**
     * @brief Add a body, or return false if the world is full
     */
    bool add(Body& body) { return bodies.push_back(&body); }

    /**
     * @brief Add a joint, or return false if the world is full
     */
    bool add(Joint& joint) { return joints.push_back(&joint); }

    /**
     * @brief Remove a body and its contacts
     */
    void remove(Body const& body)
    {
        auto it = std::find(bodies.begin(), bodies.end(), &body);
        if (it != bodies.end())
            bodies.swap_erase(it);

        for (auto arbiter = arbiters.begin(); arbiter != arbiters.end();) {
            if (arbiter->body1 == &body or arbiter->body2 == &body)
                arbiter = arbiters.erase(arbiter);
            else
                ++arbiter;
        }
    }

    /**
     * @brief Remove every body, joint, and contact
     */
    void clear()
    {
        bodies.clear();
        joints.clear();
        arbiters.clear();
    }

    /**
     * @brief Advance the simulation by dt seconds
     *
     * Note: use the same dt for every step, such as 1/60, since a body can pass
     * through a thin wall in a long step
     */
    void step(float dt)
    {
        float inv_dt = dt > 0.0f ? 1.0f / dt : 0.0f;

        broad_phase();

        for (auto* body : bodies)
            detail::integrate_forces(*body, gravity, dt);

        for (auto& arbiter : arbiters)
            if (detail::is_solvable(arbiter))
                pre_step(arbiter, settings, inv_dt);

        for (auto* joint : joints)
            pre_step(*joint, settings, inv_dt);

        for (int i = 0; i < settings.iterations; ++i) {
            for (auto& arbiter : arbiters)
                if (detail::is_solvable(arbiter))
                    apply_impulse(arbiter, settings);

            for (auto* joint : joints)
                apply_impulse(*joint);
        }

        for (auto* body : bodies)
            detail::integrate_velocity(*body, dt);
    }

    /**
     * @brief Find the bodies that touch, and update their arbiters
     *
     * Two immovable bodies are skipped, and the axis-aligned boxes around two
     * bodies are compared before `collide`, which costs more.
     */
    void broad_phase()
    {
        std::array<Vec2, Max_Bodies> extents;
        for (std::size_t i = 0; i < bodies.size(); ++i)
            extents[i] = detail::get_extents(*bodies[i]);

        for (std::size_t i = 0; i < bodies.size(); ++i) {
            Body& bi = *bodies[i];
            for (std::size_t j = i + 1; j < bodies.size(); ++j) {
                Body& bj = *bodies[j];

                if (detail::is_static(bi) and detail::is_static(bj))
                    continue;

                Body_Pair pair = make_body_pair(bi, bj);

                float dx = std::fabs(bj.position.x - bi.position.x);
                float dy = std::fabs(bj.position.y - bi.position.y);
                if (dx > extents[i].x + extents[j].x or
                    dy > extents[i].y + extents[j].y)
                    erase_arbiter(pair);
                else
                    update_arbiter(pair);
            }
        }
    }

  public:
    // bodies that touch, sorted
    Static_Vector<Arbiter, Max_Arbiters> arbiters;
    Static_Vector<Body*, Max_Bodies> bodies;
    Static_Vector<Joint*, Max_Joints> joints;

    Vec2 gravity;
    Settings settings;

  private:
    using Arbiters = Static_Vector<Arbiter, Max_Arbiters>;

    /**
     * @brief Get the position of a pair's arbiter, or where to insert it
     */
    typename Arbiters::iterator find_arbiter(Body_Pair const& pair)
    {
        return std::lower_bound(arbiters.begin(), arbiters.end(), pair);
    }

    /**
     * @brief Check if a position is the arbiter of a pair
     */
    bool is_arbiter_of(typename Arbiters::const_iterator it,
        Body_Pair const& pair) const
    {
        return it != arbiters.end() and it->body1 == pair.body1 and
               it->body2 == pair.body2;
    }

    /**
     * @brief Erase the arbiter of a pair, if there is one
     */
    void erase_arbiter(Body_Pair const& pair)
    {
        auto it = find_arbiter(pair);
        if (is_arbiter_of(it, pair))
            arbiters.erase(it);
    }

    /**
     * @brief Insert or update the arbiter of a pair, or erase it if the bodies
     * do not touch
     */
    void update_arbiter(Body_Pair const& pair)
    {
        Arbiter arbiter = make_arbiter(pair);
        auto it = find_arbiter(pair);
        bool found = is_arbiter_of(it, pair);

        if (arbiter.num_contacts == 0) {
            if (found)
                arbiters.erase(it);
        } else if (found) {
            update_contacts(
                *it, settings, arbiter.contacts, arbiter.num_contacts);
        } else {
            arbiters.insert(it, arbiter);
        }
    }
};

} // namespace thud
