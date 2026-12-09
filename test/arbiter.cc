/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#include <doctest/doctest.h>

#include <mote/arbiter.h>
#include <mote/body.h>
#include <mote/math.h>
#include <mote/settings.h>
#include <mote/world.h>

#include <cmath>

using namespace mote;

// Two dynamic boxes fully overlapping - guarantees contacts.
struct Arbiter_Fixture
{
    mote::Body a;
    mote::Body b;

    Arbiter_Fixture()
    {
        a.shape = {
            { 0.5f, 0.5f },
            1.0f
        };
        a.position = { 0.0f, 0.0f };
        b.shape = {
            { 0.5f, 0.5f },
            1.0f
        };
        b.position = { 0.0f, 0.0f }; // fully overlapping - always has contacts
    }

    ~Arbiter_Fixture() = default;
};

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: make_arbiter finds at least one contact")
{
    mote::Arbiter arb = mote::make_arbiter(a, b);
    CHECK(arb.num_contacts > 0);
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: make_arbiter computes geometric mean friction")
{
    a.friction = 0.4f;
    b.friction = 0.9f;
    mote::Arbiter arb = mote::make_arbiter(a, b);
    float expected = std::sqrt(0.4f * 0.9f);
    CHECK(arb.friction == doctest::Approx(expected));
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: make_arbiter friction with two identical surfaces")
{
    a.friction = 0.5f;
    b.friction = 0.5f;
    mote::Arbiter arb = mote::make_arbiter(a, b);
    CHECK(arb.friction == doctest::Approx(0.5f));
}

TEST_CASE("arbiter.h: make_arbiter separated bodies produce zero contacts")
{
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.position = { 5.0f, 0.0f }; // clearly separated
    mote::Arbiter arb = mote::make_arbiter(a, b);
    CHECK(arb.num_contacts == 0);
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: update_contacts carries impulses when warm_starting "
    "is on")
{
    mote::Settings settings;
    settings.warm_starting = true;

    mote::Arbiter arb = mote::make_arbiter(a, b);
    int n = arb.num_contacts;
    REQUIRE(n > 0);

    // inject accumulated impulses from a previous frame
    for (int i = 0; i < n; ++i) {
        arb.contacts[i].pn = 1.0f;
        arb.contacts[i].pt = 0.5f;
    }

    // update with a fresh set of contacts at the same geometry
    // - features will match, so impulses must be carried forward
    mote::Arbiter fresh = mote::make_arbiter(a, b);
    mote::update_contacts(arb, settings, fresh.contacts, fresh.num_contacts);

    for (int i = 0; i < arb.num_contacts; ++i) {
        CHECK(arb.contacts[i].pn == doctest::Approx(1.0f));
        CHECK(arb.contacts[i].pt == doctest::Approx(0.5f));
    }
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: update_contacts zeroes impulses when warm_starting is "
    "off")
{
    mote::Settings settings;
    settings.warm_starting = false;

    mote::Arbiter arb = mote::make_arbiter(a, b);
    int n = arb.num_contacts;
    REQUIRE(n > 0);

    for (int i = 0; i < n; ++i) {
        arb.contacts[i].pn = 1.0f;
        arb.contacts[i].pt = 0.5f;
    }

    mote::Arbiter fresh = mote::make_arbiter(a, b);
    mote::update_contacts(arb, settings, fresh.contacts, fresh.num_contacts);

    for (int i = 0; i < arb.num_contacts; ++i) {
        CHECK(arb.contacts[i].pn == 0.0f);
        CHECK(arb.contacts[i].pt == 0.0f);
    }
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: update_contacts preserves contact count")
{
    mote::Settings settings;
    settings.warm_starting = true;

    mote::Arbiter arb = mote::make_arbiter(a, b);
    int n_before = arb.num_contacts;

    mote::Arbiter fresh = mote::make_arbiter(a, b);
    mote::update_contacts(arb, settings, fresh.contacts, fresh.num_contacts);

    CHECK(arb.num_contacts == n_before);
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: pre_step computes positive mass_normal")
{
    mote::Settings settings;
    mote::Arbiter arb = mote::make_arbiter(a, b);
    REQUIRE(arb.num_contacts > 0);

    mote::pre_step(arb, settings, 60.0f);

    for (int i = 0; i < arb.num_contacts; ++i)
        CHECK(arb.contacts[i].mass_normal > 0.0f);
}

TEST_CASE_FIXTURE(Arbiter_Fixture,
    "arbiter.h: pre_step computes positive mass_tangent")
{
    mote::Settings settings;
    mote::Arbiter arb = mote::make_arbiter(a, b);
    REQUIRE(arb.num_contacts > 0);

    mote::pre_step(arb, settings, 60.0f);

    for (int i = 0; i < arb.num_contacts; ++i)
        CHECK(arb.contacts[i].mass_tangent > 0.0f);
}

TEST_CASE_FIXTURE(Arbiter_Fixture, "arbiter.h: pre_step sets non-negative bias")
{
    mote::Settings settings;
    // bias = -k_bias_factor * inv_dt * min(0, separation + 0.01)
    // separation is negative (overlapping) so bias should be non-negative
    // (it pushes bodies apart i.e. corrects in the direction of separation)
    mote::Arbiter arb = mote::make_arbiter(a, b);
    REQUIRE(arb.num_contacts > 0);

    mote::pre_step(arb, settings, 60.0f);

    for (int i = 0; i < arb.num_contacts; ++i)
        CHECK(arb.contacts[i].bias >= 0.0f);
}

TEST_CASE("arbiter.h: apply_impulse separates overlapping "
          "bodies over time")
{
    // Two dynamic boxes starting at the same position should be pushed apart
    // by the solver over a few steps.
    mote::World<> world({ 0.0f, 0.0f }, { 20 }); // no gravity

    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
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
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.position = { 0.4f, 0.0f };

    mote::Arbiter arb = mote::make_arbiter(a, b);
    REQUIRE(arb.num_contacts > 0);

    mote::Settings settings;
    settings.accumulate_impulses = true;
    mote::pre_step(arb, settings, 60.0f);
    mote::apply_impulse(arb, settings);

    for (int i = 0; i < arb.num_contacts; ++i)
        CHECK(arb.contacts[i].pn >= 0.0f);
}
