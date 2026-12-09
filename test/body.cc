/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#include <doctest/doctest.h>

#include <mote/body.h>

#include <cmath>
#include <initializer_list>

TEST_CASE("body.h: Shape is immovable without a mass")
{
    mote::Shape shape({ 2.0f, 0.5f });
    CHECK(shape.width().x == 2.0f);
    CHECK(shape.width().y == 0.5f);
    CHECK(shape.mass() == mote::k_immovable);
    CHECK(shape.inv_mass() == 0.0f);
    CHECK(shape.inv_i() == 0.0f);
}

TEST_CASE("body.h: Shape is immovable with an invalid mass")
{
    for (float mass : { 0.0f, -1.0f, NAN, INFINITY, mote::k_immovable }) {
        CAPTURE(mass);
        mote::Shape shape({ 1.0f, 1.0f }, mass);
        CHECK(shape.mass() == mote::k_immovable);
        CHECK(shape.inv_mass() == 0.0f);
        CHECK(shape.inv_i() == 0.0f);
    }
}

TEST_CASE("body.h: Shape::inv_mass")
{
    CHECK(mote::Shape({ 0.5f, 0.5f }, 4.0f).inv_mass() == 0.25f);
    CHECK(mote::Shape({ 0.5f, 0.5f }, 8.0f).inv_mass() == 0.125f);
}

TEST_CASE("body.h: Shape::inv_i")
{
    // inertia = mass * (w.x^2 + w.y^2) / 12
    CHECK(mote::Shape({ 1.0f, 1.0f }, 12.0f).inv_i() == doctest::Approx(0.5f));
    // a heavier or wider box is harder to spin
    CHECK(mote::Shape({ 1.0f, 1.0f }, 24.0f).inv_i() == doctest::Approx(0.25f));
    CHECK(
        mote::Shape({ 2.0f, 2.0f }, 12.0f).inv_i() == doctest::Approx(0.125f));
    // a box without a size never spins
    CHECK(mote::Shape({ 0.0f, 0.0f }, 1.0f).inv_i() == 0.0f);
}

TEST_CASE("body.h: Shape is constexpr")
{
    constexpr mote::Shape shape({ 1.0f, 1.0f }, 4.0f);
    static_assert(shape.inv_mass() == 0.25f);
    CHECK(shape.mass() == 4.0f);
}

TEST_CASE("body.h: Body default constructor is immovable and at rest")
{
    mote::Body b;
    CHECK(b.shape.width().x == 1.0f);
    CHECK(b.shape.width().y == 1.0f);
    CHECK(b.shape.inv_mass() == 0.0f);
    CHECK(b.position.x == 0.0f);
    CHECK(b.position.y == 0.0f);
    CHECK(b.rotation == 0.0f);
    CHECK(b.velocity.x == 0.0f);
    CHECK(b.velocity.y == 0.0f);
    CHECK(b.angular_velocity == 0.0f);
    CHECK(b.force.x == 0.0f);
    CHECK(b.force.y == 0.0f);
    CHECK(b.torque == 0.0f);
    CHECK(b.friction == 0.2f);
    CHECK_FALSE(b.is_sensor);
    CHECK_FALSE(b.is_kinematic);
}

TEST_CASE("body.h: Body constructor sets the shape")
{
    mote::Body floor({ 10.0f, 1.0f });
    CHECK(floor.shape.width().x == 10.0f);
    CHECK(floor.shape.inv_mass() == 0.0f);

    mote::Body box({ 1.0f, 2.0f }, 4.0f);
    CHECK(box.shape.width().y == 2.0f);
    CHECK(box.shape.inv_mass() == 0.25f);
}

TEST_CASE("body.h: Body keeps its motion with a new shape")
{
    mote::Body b({ 1.0f, 1.0f }, 1.0f);
    b.position = { 10.0f, 5.0f };
    b.velocity = { 3.0f, 3.0f };

    b.shape = {
        { 2.0f, 1.0f },
        5.0f
    };

    CHECK(b.shape.width().x == 2.0f);
    CHECK(b.shape.inv_mass() == doctest::Approx(0.2f));
    CHECK(b.position.x == 10.0f);
    CHECK(b.velocity.x == 3.0f);
}

TEST_CASE("body.h: Body::add_force")
{
    mote::Body b({ 0.5f, 0.5f }, 1.0f);
    b.add_force({ 1.0f, 0.0f });
    b.add_force({ 2.0f, 3.0f });
    CHECK(b.force.x == 3.0f);
    CHECK(b.force.y == 3.0f);
}
