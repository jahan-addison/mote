/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#include <doctest/doctest.h>

#include <mote/body.h>
#include <mote/joint.h>
#include <mote/math.h>
#include <mote/settings.h>
#include <mote/world.h>

#include <cmath>

using namespace mote;

// Two dynamic boxes placed symmetrically around a pin at the origin.
// With no gravity, only the joint acts.
struct Joint_Fixture
{
    mote::Body a{
        { 0.5f, 0.5f },
        1.0f
    };
    mote::Body b{
        { 0.5f, 0.5f },
        1.0f
    };

    Joint_Fixture()
    {
        a.position = { -1.0f, 0.0f };
        b.position = { 1.0f, 0.0f };
    }

    // anchor at origin: 1 unit from each body's center
    mote::Joint make_pin()
    {
        return {
            a, b, { 0.0f, 0.0f }
        };
    }
};

TEST_CASE_FIXTURE(Joint_Fixture, "joint.h: Joint constructor stores its bodies")
{
    mote::Joint pin = make_pin();
    CHECK(&pin.body1 == &a);
    CHECK(&pin.body2 == &b);
}

TEST_CASE_FIXTURE(Joint_Fixture,
    "joint.h: Joint constructor computes correct local anchors")
{
    mote::Joint pin = make_pin();
    // a is at (-1, 0) and anchor is at (0, 0), rotation is 0
    // local_anchor for a = rot_t * (anchor - a.position) = (1, 0)
    // local_anchor for b = rot_t * (anchor - b.position) = (-1, 0)
    CHECK(pin.local_anchor1.x == doctest::Approx(1.0f));
    CHECK(pin.local_anchor1.y == doctest::Approx(0.0f));
    CHECK(pin.local_anchor2.x == doctest::Approx(-1.0f));
    CHECK(pin.local_anchor2.y == doctest::Approx(0.0f));
}

TEST_CASE_FIXTURE(Joint_Fixture,
    "joint.h: Joint constructor resets accumulated impulse to zero")
{
    mote::Joint pin = make_pin();
    CHECK(pin.P.x == 0.0f);
    CHECK(pin.P.y == 0.0f);
}

TEST_CASE_FIXTURE(Joint_Fixture,
    "joint.h: Joint constructor initializes default bias_factor and softness")
{
    mote::Joint pin = make_pin();
    CHECK(pin.bias_factor == doctest::Approx(0.2f));
    CHECK(pin.softness == doctest::Approx(0.0f));
}

TEST_CASE_FIXTURE(Joint_Fixture,
    "joint.h: Joint constructor local anchors are in body-local space")
{
    // rotate a by 90 degrees and re-set; the local anchor should change
    mote::Body c;
    c.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    c.position = { -1.0f, 0.0f };
    c.rotation = k_pi / 2.0f;

    mote::Body d;
    d.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    d.position = { 1.0f, 0.0f };

    mote::Joint pin2(c, d, { 0.0f, 0.0f });

    // With c rotated 90 degrees, the anchor offset (1, 0) in world space
    // should be expressed as (0, -1) in c's local frame
    // (rot_t rotates world vector back to local)
    CHECK(pin2.local_anchor1.x == doctest::Approx(0.0f).epsilon(1e-5f));
    CHECK(pin2.local_anchor1.y == doctest::Approx(-1.0f).epsilon(1e-5f));
}

TEST_CASE_FIXTURE(Joint_Fixture,
    "joint.h: pre_step builds a non-degenerate effective mass "
    "matrix")
{
    mote::Joint pin = make_pin();
    mote::Settings settings;
    float inv_dt = 60.0f;
    mote::pre_step(pin, settings, inv_dt);

    // M = K^-1 where K is the generalized mass of the constraint.
    // det(M) != 0 means it is invertible and the constraint can be solved.
    float det = pin.M.col1.x * pin.M.col2.y - pin.M.col2.x * pin.M.col1.y;
    CHECK(det != doctest::Approx(0.0f).epsilon(1e-10f));
}

TEST_CASE_FIXTURE(Joint_Fixture,
    "joint.h: pre_step rotates local anchors to world space")
{
    mote::Joint pin = make_pin();
    mote::Settings settings;
    mote::pre_step(pin, settings, 60.0f);
    // body rotations are 0, so r1 == local_anchor1 and r2 == local_anchor2
    CHECK(pin.r1.x == doctest::Approx(pin.local_anchor1.x).epsilon(1e-5f));
    CHECK(pin.r1.y == doctest::Approx(pin.local_anchor1.y).epsilon(1e-5f));
    CHECK(pin.r2.x == doctest::Approx(pin.local_anchor2.x).epsilon(1e-5f));
    CHECK(pin.r2.y == doctest::Approx(pin.local_anchor2.y).epsilon(1e-5f));
}

TEST_CASE_FIXTURE(Joint_Fixture,
    "joint.h: pre_step bias is zero when constraint is already "
    "satisfied")
{
    mote::Joint pin = make_pin();
    // At construction both anchor points are already coincident at the origin,
    // so dp = p2 - p1 = 0 and bias should be zero
    mote::Settings settings;
    settings.position_correction = true;
    mote::pre_step(pin, settings, 60.0f);
    CHECK(pin.bias.x == doctest::Approx(0.0f).epsilon(1e-6f));
    CHECK(pin.bias.y == doctest::Approx(0.0f).epsilon(1e-6f));
}

TEST_CASE("joint.h: pre_step bias is non-zero when anchor "
          "points have drifted")
{
    mote::Settings settings;
    settings.position_correction = true;

    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { -2.0f, 0.0f }; // further from anchor than at set() time

    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.position = { 2.0f, 0.0f };

    // set with a and b at their current positions, then move a to drift
    mote::Joint pin(a, b, { 0.0f, 0.0f });
    a.position = { -3.0f, 0.0f }; // drift a 1 unit further

    mote::pre_step(pin, settings, 60.0f);

    // p1 = a.position + r1 is now at (-2, 0) instead of (0, 0)
    // dp = p2 - p1 != 0, so bias should be non-zero
    float bias_len =
        std::sqrt(pin.bias.x * pin.bias.x + pin.bias.y * pin.bias.y);
    CHECK(bias_len > 0.0f);
}

TEST_CASE("joint.h: Joint constraint keeps anchor points close after "
          "applied velocity")
{
    // Give both bodies velocities pulling them apart from the joint anchor.
    // After running the simulation for many steps the constraint should have
    // corrected most of the drift - the two world-space anchor points should
    // still be close to each other.

    mote::World<> world({ 0.0f, 0.0f }, { 20 });

    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { -1.0f, 0.0f };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.position = { 1.0f, 0.0f };

    mote::Joint pin(a, b, { 0.0f, 0.0f });

    world.add(a);
    world.add(b);
    world.add(pin);

    // push both bodies away from the anchor
    a.velocity = { -8.0f, 0.0f };
    b.velocity = { 8.0f, 0.0f };

    for (int i = 0; i < 60; ++i)
        world.step(1.0f / 60.0f);

    // compute the world-space pin point on each body
    // rotation should be small after a pure x-velocity push so local frame
    // is approximately the world frame
    Mat22 rot_a(a.rotation);
    Mat22 rot_b(b.rotation);
    Vec2 p1 = a.position + rot_a * pin.local_anchor1;
    Vec2 p2 = b.position + rot_b * pin.local_anchor2;

    float error = (p2 - p1).length();
    CHECK(error < 1.0f); // constraint pulled them back - error is bounded
}

TEST_CASE("joint.h: Joint with stiffer bias_factor corrects drift faster")
{
    // Seed a 1-unit position error directly by teleporting b after set().
    // The bias term corrects position error at rate (1 - bias_factor)^step,
    // so a higher factor converges faster. After 5 steps:
    //   factor=0.8: error * (0.2)^5 ≈ 0.03 %
    //   factor=0.1: error * (0.9)^5 ≈ 59 %

    auto run = [](float factor) -> float {
        mote::World<> world({ 0.0f, 0.0f }, { 10 });
        mote::Body a, b;
        a.shape = {
            { 0.5f, 0.5f },
            1.0f
        };
        a.position = { -1.0f, 0.0f };
        b.shape = {
            { 0.5f, 0.5f },
            1.0f
        };
        b.position = { 1.0f, 0.0f };

        mote::Joint pin(a, b, { 0.0f, 0.0f }); // local_anchor2 = {-1, 0}
        pin.bias_factor = factor;

        // Teleport b to introduce ~1.5-unit error at the pin.
        // local_anchor2 stays {-1, 0}, so world_pin2 = 2.5 - 1 = 1.5 ≠ 0.
        b.position = { 2.5f, 0.0f };

        world.add(a);
        world.add(b);
        world.add(pin);

        for (int i = 0; i < 5; ++i)
            world.step(1.0f / 60.0f);

        Mat22 rot_a(a.rotation);
        Mat22 rot_b(b.rotation);
        Vec2 p1 = a.position + rot_a * pin.local_anchor1;
        Vec2 p2 = b.position + rot_b * pin.local_anchor2;
        return (p2 - p1).length();
    };

    float error_low = run(0.1f);
    float error_high = run(0.8f);
    CHECK(error_high < error_low);
}
