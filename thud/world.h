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

#include <algorithm>            // for find
#include <array>                // for array
#include <cmath>                // for cos, fabs, sin
#include <cstddef>              // for size_t
#include <thud/arbiter.h>       // for Arbiter, make_arbiter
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
 *    world.arbiters().empty(); // false once the box lands
 *
 ****************************************************************************/

namespace thud {

namespace detail {

/**
 * @brief Get the half-extents of the axis-aligned box around a body
 */
inline Vec2 get_extents(Body const& body)
{
    Vec2 h = 0.5f * body.shape.width();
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
    if (body.shape.inv_mass() == 0.0f)
        return;
    body.velocity += dt * (gravity + body.shape.inv_mass() * body.force);
    body.angular_velocity += dt * body.shape.inv_i() * body.torque;
}

/**
 * @brief Move a body by its velocity, and clear its forces
 */
constexpr void integrate_velocity(Body& body, float dt)
{
    if (body.shape.inv_mass() == 0.0f and not body.is_kinematic)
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
    return body.shape.inv_mass() == 0.0f and not body.is_sensor and
           not body.is_kinematic;
}

/**
 * @brief Check if the solver can push an arbiter's bodies apart
 */
constexpr bool is_solvable(Arbiter const& arbiter)
{
    Body const& body1 = *arbiter.body1;
    Body const& body2 = *arbiter.body2;
    return not body1.is_sensor and not body2.is_sensor and
           (body1.shape.inv_mass() > 0.0f or body2.shape.inv_mass() > 0.0f);
}

/**
 * @brief Check if the solver can pull a joint's bodies together
 */
constexpr bool is_solvable(Joint const& joint)
{
    return joint.body1.shape.inv_mass() > 0.0f or
           joint.body2.shape.inv_mass() > 0.0f;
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
    using Arbiters = Static_Vector<Arbiter, Max_Arbiters>;
    using Bodies = Static_Vector<Body*, Max_Bodies>;
    using Joints = Static_Vector<Joint*, Max_Joints>;

  public:
    // contacts, in the order their bodies were added
    Arbiters const& arbiters() const { return arbiters_; }
    Bodies const& bodies() const { return bodies_; }
    Joints const& joints() const { return joints_; }

    /**
     * @brief Get the number of contacts in the last step that did not fit
     */
    std::size_t dropped_arbiters() const { return dropped_arbiters_; }

  public:
    /**
     * @brief Add a body, or return false if the world is full or already has it
     */
    bool add(Body& body)
    {
        return not contains(bodies_, body) and bodies_.push_back(&body);
    }

    /**
     * @brief Add a joint, or return false if the world is full, already has it,
     * or does not have its bodies
     */
    bool add(Joint& joint)
    {
        return not contains(joints_, joint) and
               contains(bodies_, joint.body1) and
               contains(bodies_, joint.body2) and joints_.push_back(&joint);
    }

    /**
     * @brief Remove a body with its contacts and joints, or return false if the
     * world does not have it
     */
    bool remove(Body const& body)
    {
        auto it = std::find(bodies_.begin(), bodies_.end(), &body);
        if (it == bodies_.end())
            return false;
        bodies_.erase(it);

        erase_if(arbiters_, [&](Arbiter const& arbiter) {
            return arbiter.body1 == &body or arbiter.body2 == &body;
        });
        erase_if(joints_, [&](Joint const* joint) {
            return &joint->body1 == &body or &joint->body2 == &body;
        });
        return true;
    }

    /**
     * @brief Remove a joint, or return false if the world does not have it
     */
    bool remove(Joint const& joint)
    {
        auto it = std::find(joints_.begin(), joints_.end(), &joint);
        if (it == joints_.end())
            return false;
        joints_.erase(it);
        return true;
    }

    /**
     * @brief Remove every body, joint, and contact
     */
    void clear()
    {
        bodies_.clear();
        joints_.clear();
        arbiters_.clear();
        dropped_arbiters_ = 0;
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

        for (auto* body : bodies_)
            detail::integrate_forces(*body, gravity, dt);

        for (auto& arbiter : arbiters_)
            if (detail::is_solvable(arbiter))
                pre_step(arbiter, settings, inv_dt);

        for (auto* joint : joints_)
            if (detail::is_solvable(*joint))
                pre_step(*joint, settings, inv_dt);

        for (int i = 0; i < settings.iterations; ++i) {
            for (auto& arbiter : arbiters_)
                if (detail::is_solvable(arbiter))
                    apply_impulse(arbiter, settings);

            for (auto* joint : joints_)
                if (detail::is_solvable(*joint))
                    apply_impulse(*joint);
        }

        for (auto* body : bodies_)
            detail::integrate_velocity(*body, dt);
    }

  public:
    Vec2 gravity;
    Settings settings;

  private:
    /**
     * @brief Check if a list has a body or a joint
     */
    template<typename List, typename T>
    static bool contains(List const& list, T const& value)
    {
        return std::find(list.begin(), list.end(), &value) != list.end();
    }

    /**
     * @brief Erase each value of a list that satisfies a predicate
     */
    template<typename List, typename Predicate>
    static void erase_if(List& list, Predicate predicate)
    {
        for (auto it = list.begin(); it != list.end();)
            it = predicate(*it) ? list.erase(it) : it + 1;
    }

    /**
     * @brief Find the bodies that touch, and update their arbiters
     *
     * Two static bodies are skipped, and the axis-aligned boxes around two
     * bodies are compared before `collide`, which costs more.
     *
     * Note: the arbiters are in the order their bodies were added, the same
     * order as the pairs of bodies below, so `it` is the arbiter of the current
     * pair or where to insert it
     */
    void broad_phase()
    {
        std::array<Vec2, Max_Bodies> extents;
        for (std::size_t i = 0; i < bodies_.size(); ++i)
            extents[i] = detail::get_extents(*bodies_[i]);

        auto it = arbiters_.begin();
        dropped_arbiters_ = 0;

        for (std::size_t i = 0; i < bodies_.size(); ++i)
            for (std::size_t j = i + 1; j < bodies_.size(); ++j) {
                Body& body1 = *bodies_[i];
                Body& body2 = *bodies_[j];

                bool overlap = not(detail::is_static(body1) and
                                   detail::is_static(body2)) and
                               std::fabs(body2.position.x - body1.position.x) <=
                                   extents[i].x + extents[j].x and
                               std::fabs(body2.position.y - body1.position.y) <=
                                   extents[i].y + extents[j].y;

                it = overlap ? update_arbiter(it, make_arbiter(body1, body2))
                             : erase_arbiter(it, body1, body2);
            }
    }

    /**
     * @brief Check if a position is the arbiter of two bodies
     */
    bool is_arbiter_of(typename Arbiters::const_iterator it,
        Body const& body1,
        Body const& body2) const
    {
        return it != arbiters_.end() and it->body1 == &body1 and
               it->body2 == &body2;
    }

    /**
     * @brief Erase the arbiter of two bodies if it is at a position, and get
     * the position of the next arbiter
     */
    typename Arbiters::iterator erase_arbiter(typename Arbiters::iterator it,
        Body const& body1,
        Body const& body2)
    {
        return is_arbiter_of(it, body1, body2) ? arbiters_.erase(it) : it;
    }

    /**
     * @brief Insert, update, or erase the arbiter at a position, and get the
     * position of the next arbiter
     */
    typename Arbiters::iterator update_arbiter(typename Arbiters::iterator it,
        Arbiter const& arbiter)
    {
        if (arbiter.num_contacts == 0)
            return erase_arbiter(it, *arbiter.body1, *arbiter.body2);

        if (is_arbiter_of(it, *arbiter.body1, *arbiter.body2)) {
            update_contacts(
                *it, settings, arbiter.contacts, arbiter.num_contacts);
            return it + 1;
        }

        if (arbiters_.insert(it, arbiter))
            return it + 1;

        ++dropped_arbiters_;
        return it;
    }

  private:
    Arbiters arbiters_;
    Bodies bodies_;
    Joints joints_;
    std::size_t dropped_arbiters_{ 0 };
};

} // namespace thud
