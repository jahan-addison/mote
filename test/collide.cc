/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#include <doctest/doctest.h>

#include <mote/body.h>
#include <mote/collide.h>
#include <mote/math.h>

using namespace mote;

TEST_CASE("collide.h: collide returns 0 for clearly separated boxes")
{
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.position = { 5.0f, 0.0f }; // 5 units apart; extents are 0.5 each

    mote::Contacts contacts;
    int n = collide(contacts, a, b);
    CHECK(n == 0);
}

TEST_CASE("collide.h: collide returns 0 for boxes separated in y")
{
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.position = { 0.0f, 10.0f };

    mote::Contacts contacts;
    int n = collide(contacts, a, b);
    CHECK(n == 0);
}

TEST_CASE("collide.h: collide returns contacts for overlapping boxes")
{
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.position = { 0.3f,
        0.0f }; // centers 0.3 apart; h=0.25 each -> 0.2 overlap

    mote::Contacts contacts;
    int n = collide(contacts, a, b);
    CHECK(n > 0);
}

TEST_CASE("collide.h: collide returns contacts for vertically "
          "overlapping boxes")
{
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.position = { 0.0f,
        0.3f }; // centers 0.3 apart; h=0.25 each -> 0.2 overlap

    mote::Contacts contacts;
    int n = collide(contacts, a, b);
    CHECK(n > 0);
}

TEST_CASE("collide.h: collide contact count is at most 2")
{
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.position = { 0.5f, 0.0f };

    mote::Contacts contacts;
    int n = collide(contacts, a, b);
    CHECK(n <= 2);
}

TEST_CASE("collide.h: collide separation is negative when boxes overlap")
{
    // separation < 0 means the boxes are penetrating each other
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.position = { 0.3f, 0.0f }; // h=0.25 each -> 0.2 overlap

    mote::Contacts contacts;
    int n = collide(contacts, a, b);
    REQUIRE(n > 0);

    for (int i = 0; i < n; ++i)
        CHECK(contacts[i].separation < 0.0f);
}

TEST_CASE("collide.h: collide separation is proportional to overlap depth")
{
    // more overlap should produce a more negative separation value
    mote::Body a, b1, b2;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b1.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b2.shape = {
        { 0.5f, 0.5f },
        1.0f
    };

    a.position = { 0.0f, 0.0f };
    b1.position = { 0.4f, 0.0f }; // h=0.25 each -> 0.1 overlap
    b2.position = { 0.1f, 0.0f }; // h=0.25 each -> 0.4 overlap (deeper)

    mote::Contacts c1, c2;
    int n1 = collide(c1, a, b1);
    int n2 = collide(c2, a, b2);

    REQUIRE(n1 > 0);
    REQUIRE(n2 > 0);

    // b2 overlaps more deeply so its separation should be more negative
    CHECK(c2[0].separation < c1[0].separation);
}

TEST_CASE("collide.h: collide normal points from A toward B (x axis)")
{
    // B is to the right of A - normal should point in +x
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.position = { 0.4f,
        0.0f }; // h=0.25 each -> 0.1 overlap; B is to the right

    mote::Contacts contacts;
    int n = collide(contacts, a, b);
    REQUIRE(n > 0);

    CHECK(contacts[0].normal.x > 0.0f);
    CHECK(contacts[0].normal.y == doctest::Approx(0.0f).epsilon(1e-5f));
}

TEST_CASE("collide.h: collide normal points from A toward B (y axis)")
{
    // B is above A - normal should point in +y
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.position = { 0.0f, 0.4f }; // h=0.25 each -> 0.1 overlap; B is above

    mote::Contacts contacts;
    int n = collide(contacts, a, b);
    REQUIRE(n > 0);

    CHECK(contacts[0].normal.x == doctest::Approx(0.0f).epsilon(1e-5f));
    CHECK(contacts[0].normal.y > 0.0f);
}

TEST_CASE("collide.h: collide contact normal is a unit vector")
{
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.position = { 0.3f, 0.0f }; // h=0.25 each -> 0.2 overlap

    mote::Contacts contacts;
    int n = collide(contacts, a, b);
    REQUIRE(n > 0);

    for (int i = 0; i < n; ++i)
        CHECK(contacts[i].normal.length() ==
              doctest::Approx(1.0f).epsilon(1e-5f));
}

TEST_CASE("collide.h: collide produces two contacts for wide "
          "face-on-face overlap")
{
    // Two wide boxes overlapping along the y axis - both corners of the
    // incident edge are within the reference face, so both contact points
    // should survive the clip.
    mote::Body a, b;
    a.shape = {
        { 2.0f, 0.5f },
        1.0f
    };
    b.shape = {
        { 2.0f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.position = { 0.0f,
        0.4f }; // h_y=0.25 each -> 0.1 overlap; wide face -> 2 contacts

    mote::Contacts contacts;
    int n = collide(contacts, a, b);
    CHECK(n == 2);
}

TEST_CASE("collide.h: collide works when one box is rotated")
{
    // rotate b by 45 degrees; it should still overlap if close enough
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    a.position = { 0.0f, 0.0f };
    b.position = { 0.5f, 0.0f };
    b.rotation = k_pi / 4.0f;

    mote::Contacts contacts;
    int n = mote::collide(contacts, a, b);
    // may or may not overlap at this distance - just must not crash
    CHECK(n >= 0);
    CHECK(n <= 2);
}
