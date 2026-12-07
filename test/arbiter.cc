/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#include <doctest/doctest.h>

#include <thud/arbiter.h>
#include <thud/body.h>
#include <thud/math.h>
#include <thud/settings.h>
#include <thud/world.h>

#include <cmath>

using namespace thud;

// Two dynamic boxes fully overlapping - guarantees contacts.
struct Arbiter_Fixture
{
    thud::Body a;
    thud::Body b;

    Arbiter_Fixture()
    {
        a.set_motion({ 0.5f, 0.5f }, 1.0f);
        a.position = { 0.0f, 0.0f };
        b.set_motion({ 0.5f, 0.5f }, 1.0f);
        b.position = { 0.0f, 0.0f }; // fully overlapping - always has contacts
    }

    ~Arbiter_Fixture() = default;
};

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: make_body_pair sorts body pointers")
{
    thud::Arbiter arb1 = thud::make_arbiter(thud::make_body_pair(a, b));
    thud::Arbiter arb2 = thud::make_arbiter(thud::make_body_pair(b, a));
    // both orderings must produce the same internal body1/body2
    CHECK(arb1.body1 == arb2.body1);
    CHECK(arb1.body2 == arb2.body2);
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: make_arbiter finds at least one contact")
{
    thud::Arbiter arb = thud::make_arbiter(thud::make_body_pair(a, b));
    CHECK(arb.num_contacts > 0);
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: make_arbiter computes geometric mean friction")
{
    a.friction = 0.4f;
    b.friction = 0.9f;
    thud::Arbiter arb = thud::make_arbiter(thud::make_body_pair(a, b));
    float expected = std::sqrt(0.4f * 0.9f);
    CHECK(arb.friction == doctest::Approx(expected));
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: make_arbiter friction with two identical surfaces")
{
    a.friction = 0.5f;
    b.friction = 0.5f;
    thud::Arbiter arb = thud::make_arbiter(thud::make_body_pair(a, b));
    CHECK(arb.friction == doctest::Approx(0.5f));
}

TEST_CASE("arbiter.h: make_arbiter separated bodies produce zero contacts")
{
    thud::Body a, b;
    a.set_motion({ 0.5f, 0.5f }, 1.0f);
    a.position = { 0.0f, 0.0f };
    b.set_motion({ 0.5f, 0.5f }, 1.0f);
    b.position = { 5.0f, 0.0f }; // clearly separated
    thud::Arbiter arb = thud::make_arbiter(thud::make_body_pair(a, b));
    CHECK(arb.num_contacts == 0);
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: update_contacts carries impulses when warm_starting "
    "is on")
{
    thud::Settings settings;
    settings.warm_starting = true;

    thud::Arbiter arb = thud::make_arbiter(thud::make_body_pair(a, b));
    int n = arb.num_contacts;
    REQUIRE(n > 0);

    // inject accumulated impulses from a previous frame
    for (int i = 0; i < n; ++i) {
        arb.contacts[i].pn = 1.0f;
        arb.contacts[i].pt = 0.5f;
    }

    // update with a fresh set of contacts at the same geometry
    // - features will match, so impulses must be carried forward
    thud::Arbiter fresh = thud::make_arbiter(thud::make_body_pair(a, b));
    thud::update_contacts(arb, settings, fresh.contacts, fresh.num_contacts);

    for (int i = 0; i < arb.num_contacts; ++i) {
        CHECK(arb.contacts[i].pn == doctest::Approx(1.0f));
        CHECK(arb.contacts[i].pt == doctest::Approx(0.5f));
    }
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: update_contacts zeroes impulses when warm_starting is "
    "off")
{
    thud::Settings settings;
    settings.warm_starting = false;

    thud::Arbiter arb = thud::make_arbiter(thud::make_body_pair(a, b));
    int n = arb.num_contacts;
    REQUIRE(n > 0);

    for (int i = 0; i < n; ++i) {
        arb.contacts[i].pn = 1.0f;
        arb.contacts[i].pt = 0.5f;
    }

    thud::Arbiter fresh = thud::make_arbiter(thud::make_body_pair(a, b));
    thud::update_contacts(arb, settings, fresh.contacts, fresh.num_contacts);

    for (int i = 0; i < arb.num_contacts; ++i) {
        CHECK(arb.contacts[i].pn == 0.0f);
        CHECK(arb.contacts[i].pt == 0.0f);
    }
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: update_contacts preserves contact count")
{
    thud::Settings settings;
    settings.warm_starting = true;

    thud::Arbiter arb = thud::make_arbiter(thud::make_body_pair(a, b));
    int n_before = arb.num_contacts;

    thud::Arbiter fresh = thud::make_arbiter(thud::make_body_pair(a, b));
    thud::update_contacts(arb, settings, fresh.contacts, fresh.num_contacts);

    CHECK(arb.num_contacts == n_before);
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: pre_step computes positive mass_normal")
{
    thud::Settings settings;
    thud::Arbiter arb = thud::make_arbiter(thud::make_body_pair(a, b));
    REQUIRE(arb.num_contacts > 0);

    thud::pre_step(arb, settings, 60.0f);

    for (int i = 0; i < arb.num_contacts; ++i)
        CHECK(arb.contacts[i].mass_normal > 0.0f);
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: pre_step computes positive mass_tangent")
{
    thud::Settings settings;
    thud::Arbiter arb = thud::make_arbiter(thud::make_body_pair(a, b));
    REQUIRE(arb.num_contacts > 0);

    thud::pre_step(arb, settings, 60.0f);

    for (int i = 0; i < arb.num_contacts; ++i)
        CHECK(arb.contacts[i].mass_tangent > 0.0f);
}

TEST_CASE_FIXTURE(Arbiter_Fixture, "arbiter.h: pre_step sets non-negative bias")
{
    thud::Settings settings;
    // bias = -k_bias_factor * inv_dt * min(0, separation + 0.01)
    // separation is negative (overlapping) so bias should be non-negative
    // (it pushes bodies apart i.e. corrects in the direction of separation)
    thud::Arbiter arb = thud::make_arbiter(thud::make_body_pair(a, b));
    REQUIRE(arb.num_contacts > 0);

    thud::pre_step(arb, settings, 60.0f);

    for (int i = 0; i < arb.num_contacts; ++i)
        CHECK(arb.contacts[i].bias >= 0.0f);
}

TEST_CASE("arbiter.h: apply_impulse separates overlapping "
          "bodies over time")
{
    // Two dynamic boxes starting at the same position should be pushed apart
    // by the solver over a few steps.
    thud::World<> world({ 0.0f, 0.0f }, { 20 }); // no gravity

    thud::Body a, b;
    a.set_motion({ 0.5f, 0.5f }, 1.0f);
    a.position = { 0.0f, 0.0f };
    b.set_motion({ 0.5f, 0.5f }, 1.0f);
    b.position = { 0.0f, 0.0f };

    world.add(a);
    world.add(b);

    for (int i = 0; i < 60; ++i)
        world.step(1.0f / 60.0f);

    // after 60 steps the bodies should have separated
    float dx = a.position.x - b.position.x;
    float dy = a.position.y - b.position.y;
    float dist = std::sqrt(dx * dx + dy * dy);
    CHECK(dist > 0.5f);
}

TEST_CASE("arbiter.h: apply_impulse normal impulse is non-negative")
{
    // The normal impulse constraint (pn >= 0) means bodies can only push,
    // never pull. After pre_step and apply_impulse, pn must be >= 0.
    thud::Body a, b;
    a.set_motion({ 0.5f, 0.5f }, 1.0f);
    a.position = { 0.0f, 0.0f };
    b.set_motion({ 0.5f, 0.5f }, 1.0f);
    b.position = { 0.4f, 0.0f };

    thud::Arbiter arb = thud::make_arbiter(thud::make_body_pair(a, b));
    REQUIRE(arb.num_contacts > 0);

    thud::Settings settings;
    settings.accumulate_impulses = true;
    thud::pre_step(arb, settings, 60.0f);
    thud::apply_impulse(arb, settings);

    for (int i = 0; i < arb.num_contacts; ++i)
        CHECK(arb.contacts[i].pn >= 0.0f);
}
