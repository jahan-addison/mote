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
#include <mote/world.h>

#include <array>
#include <cstddef>
#include <initializer_list>

// A dynamic box falling toward a static floor.
struct World_Fixture
{
    mote::Body floor;
    mote::Body box;
    mote::World<> world;

    World_Fixture()
        : world({ 0.0f, -10.0f }, { 10 })
    {
        floor.shape = mote::Shape({ 10.0f, 0.5f });
        floor.position = { 0.0f, -5.0f }; // static - default-constructed

        box.shape = {
            { 0.5f, 0.5f },
            1.0f
        };
        box.position = { 0.0f, 3.0f }; // well above the floor

        world.add(floor);
        world.add(box);
    }

    ~World_Fixture() = default;
};

TEST_CASE("world.h: World::add registers bodies")
{
    mote::World<> world({ 0.0f, -10.0f }, { 10 });
    mote::Body a, b;
    world.add(a);
    world.add(b);
    CHECK(world.bodies().size() == 2);
}

TEST_CASE("world.h: World::add registers joints")
{
    mote::World<> world({ 0.0f, -10.0f }, { 10 });
    mote::Body a, b;
    a.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    b.position = { 2.0f, 0.0f };
    world.add(a);
    world.add(b);
    mote::Joint j(a, b, { 1.0f, 0.0f });
    world.add(j);
    CHECK(world.joints().size() == 1);
}

TEST_CASE("world.h: World::clear empties bodies, joints, and arbiters")
{
    mote::World<> world({ 0.0f, -10.0f }, { 10 });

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
    b.position = { 0.0f, 0.0f }; // overlapping - forces a contact

    world.add(a);
    world.add(b);
    world.step(1.0f / 60.0f); // produces at least one arbiter
    REQUIRE(!world.arbiters().empty());

    world.clear();

    CHECK(world.bodies().empty());
    CHECK(world.joints().empty());
    CHECK(world.arbiters().empty());
}

TEST_CASE_FIXTURE(World_Fixture,
    "world.h: World::step applies gravity to dynamic body")
{
    float vy_before = box.velocity.y;
    world.step(1.0f / 60.0f);
    // gravity is -10 m/s^2; after one step velocity.y must decrease
    CHECK(box.velocity.y < vy_before);
}

TEST_CASE_FIXTURE(World_Fixture,
    "world.h: World::step clears force after integration")
{
    box.add_force({ 5.0f, 0.0f });
    world.step(1.0f / 60.0f);
    CHECK(box.force.x == 0.0f);
    CHECK(box.force.y == 0.0f);
}

TEST_CASE_FIXTURE(World_Fixture,
    "world.h: World::step clears torque after integration")
{
    box.torque = 2.0f;
    world.step(1.0f / 60.0f);
    CHECK(box.torque == 0.0f);
}

TEST_CASE_FIXTURE(World_Fixture,
    "world.h: World::step add_force changes velocity proportionally")
{
    // With no other forces or contacts, a horizontal push should
    // change velocity.x by F * inv_mass * dt
    box.position = { 0.0f, 100.0f }; // far from the floor - no contacts
    box.add_force({ 10.0f, 0.0f });

    float expected_dvx = 10.0f * box.shape.inv_mass() * (1.0f / 60.0f);
    world.step(1.0f / 60.0f);

    // velocity.x should have increased by roughly expected_dvx
    // (gravity only acts in y, so x is clean)
    CHECK(box.velocity.x == doctest::Approx(expected_dvx).epsilon(1e-5f));
}

TEST_CASE_FIXTURE(World_Fixture,
    "world.h: World::step updates position by velocity * dt")
{
    // Give the box a known horizontal velocity; check position shifts
    box.position = { 0.0f, 100.0f }; // far from floor - no contacts
    box.velocity = { 6.0f, 0.0f };
    float x_before = box.position.x;
    world.step(1.0f / 60.0f);
    // position.x += velocity.x * dt = 6 / 60 = 0.1
    CHECK(box.position.x ==
          doctest::Approx(x_before + 6.0f / 60.0f).epsilon(1e-5f));
}

TEST_CASE_FIXTURE(World_Fixture,
    "world.h: World::step does not move static body")
{
    mote::Vec2 pos_before = floor.position;
    world.step(1.0f / 60.0f);
    CHECK(floor.position.x == pos_before.x);
    CHECK(floor.position.y == pos_before.y);
    CHECK(floor.velocity.x == 0.0f);
    CHECK(floor.velocity.y == 0.0f);
}

TEST_CASE("world.h: World::step produces arbiter for "
          "overlapping bodies")
{
    mote::World<> world({ 0.0f, -10.0f }, { 10 });

    // place two dynamic boxes on top of each other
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
    world.step(0.0f);

    CHECK(!world.arbiters().empty());
}

TEST_CASE("world.h: World::step skips two static bodies")
{
    mote::World<> world({ 0.0f, -10.0f }, { 10 });

    // both bodies are default-constructed (static - inv_mass = 0)
    mote::Body wall, floor;
    wall.shape = mote::Shape({ 0.5f, 5.0f });
    wall.position = { 0.0f, 0.0f };
    floor.shape = mote::Shape({ 5.0f, 0.5f });
    floor.position = { 0.0f, 0.0f }; // overlapping wall

    world.add(wall);
    world.add(floor);
    world.step(0.0f);

    CHECK(world.arbiters().empty());
}

TEST_CASE("world.h: World::step removes arbiter when bodies separate")
{
    mote::World<> world({ 0.0f, 0.0f }, { 10 }); // no gravity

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
    b.position = { 0.5f, 0.0f }; // overlapping

    world.add(a);
    world.add(b);
    world.step(0.0f);
    REQUIRE(!world.arbiters().empty());

    // move b far away
    b.position = { 100.0f, 0.0f };
    world.step(0.0f);

    CHECK(world.arbiters().empty());
}

TEST_CASE("world.h: World::step produces arbiters when bodies collide")
{
    // drop a dynamic box directly onto a static floor that it is already
    // touching so contact is detected on the first step
    mote::World<> world({ 0.0f, -10.0f }, { 10 });

    mote::Body floor;
    floor.shape = mote::Shape({ 10.0f, 0.5f });
    floor.position = { 0.0f,
        -0.4f }; // h_y=0.25 -> top at -0.15; box bottom at -0.25 -> 0.1 overlap

    mote::Body box;
    box.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    box.position = { 0.0f, 0.0f }; // resting on the floor

    world.add(floor);
    world.add(box);
    world.step(1.0f / 60.0f);

    CHECK(!world.arbiters().empty());
}

TEST_CASE("world.h: World::step - dynamic box does not sink through "
          "static floor")
{
    // Run the simulation long enough for a falling box to sit and settle.
    // The box's final y position should be above the floor surface.
    mote::World<> world({ 0.0f, -10.0f }, { 10 });

    mote::Body floor;
    floor.shape = mote::Shape({ 10.0f, 0.5f });
    floor.position = { 0.0f, -5.0f };

    mote::Body box;
    box.shape = {
        { 0.5f, 0.5f },
        1.0f
    };
    box.position = { 0.0f, 0.0f };

    world.add(floor);
    world.add(box);

    for (int i = 0; i < 120; ++i)
        world.step(1.0f / 60.0f);

    // floor top = -5.0 + 0.5*0.5 = -4.75   (width is full dim, h = width/2)
    // box  bottom = box.position.y - 0.5*0.5
    float box_bottom = box.position.y - 0.25f;
    float floor_top = floor.position.y + 0.25f;
    CHECK(box_bottom >=
          floor_top - 0.1f); // 0.1 tolerance for allowed penetration
}

TEST_CASE("world.h: World::step keeps the velocity of two kinematic bodies")
{
    mote::World<> world({ 0.0f, -10.0f });

    mote::Body a, b;
    a.is_kinematic = true;
    a.position = { -0.9f, 0.0f };
    a.velocity = { 1.0f, 0.0f };
    b.is_kinematic = true;

    world.add(a);
    world.add(b);
    world.step(1.0f / 60.0f);

    CHECK(world.arbiters().size() == 1);
    CHECK(a.velocity.x == 1.0f);
    CHECK(a.position.x == doctest::Approx(-0.9f + 1.0f / 60.0f));
    CHECK(b.position.x == 0.0f);
}

TEST_CASE("world.h: World::step finds a kinematic body and a wall in any order")
{
    for (bool wall_first : { true, false }) {
        CAPTURE(wall_first);
        mote::World<> world({ 0.0f, -10.0f });

        mote::Body wall, bullet;
        bullet.is_kinematic = true;
        bullet.position = { -0.9f, 0.0f };
        bullet.velocity = { 1.0f, 0.0f };

        if (wall_first)
            world.add(wall);
        world.add(bullet);
        if (not wall_first)
            world.add(wall);
        world.step(1.0f / 60.0f);

        CHECK(world.arbiters().size() == 1);
        CHECK(bullet.velocity.x == 1.0f);
        CHECK(bullet.position.x == doctest::Approx(-0.9f + 1.0f / 60.0f));
        CHECK(wall.position.x == 0.0f);
    }
}

TEST_CASE("world.h: World::step does not depend on the address of a body")
{
    // a leaning stack, with its bodies in memory forwards and backwards
    auto run = [](bool reverse) {
        constexpr std::size_t k_size = 7;
        std::array<mote::Body, k_size> memory;
        auto at = [&](std::size_t i) -> mote::Body& {
            return memory[reverse ? k_size - 1 - i : i];
        };

        mote::World<> world({ 0.0f, -10.0f });
        at(0).shape = mote::Shape({ 20.0f, 1.0f });
        world.add(at(0));
        for (std::size_t i = 1; i < k_size; ++i) {
            auto n = static_cast<float>(i);
            at(i).shape = {
                { 1.0f, 1.0f },
                1.0f
            };
            at(i).position = { 0.07f * n, 1.02f * n };
            world.add(at(i));
        }

        for (int i = 0; i < 300; ++i) {
            if (i == 150)
                world.remove(at(3));
            world.step(1.0f / 60.0f);
        }
        return at(k_size - 1);
    };

    mote::Body forwards = run(false);
    mote::Body backwards = run(true);

    CHECK(forwards.position.x == backwards.position.x);
    CHECK(forwards.position.y == backwards.position.y);
    CHECK(forwards.rotation == backwards.rotation);
}

TEST_CASE("world.h: World::add returns false when the world is full")
{
    mote::World<2, 1, 1> world({ 0.0f, 0.0f });
    mote::Body a({ 1.0f, 1.0f }, 1.0f);
    mote::Body b;
    mote::Body c;
    mote::Joint j(a, b, { 0.0f, 0.0f });
    mote::Joint k(a, b, { 1.0f, 0.0f });

    CHECK(world.add(a));
    CHECK(world.add(b));
    CHECK_FALSE(world.add(c));
    CHECK(world.add(j));
    CHECK_FALSE(world.add(k));
    CHECK(world.bodies().size() == 2);
    CHECK(world.joints().size() == 1);
}

TEST_CASE("world.h: World::add returns false for the same body or joint")
{
    mote::World<> world({ 0.0f, 0.0f });
    mote::Body a, b;
    mote::Joint j(a, b, { 0.0f, 0.0f });

    CHECK(world.add(a));
    CHECK_FALSE(world.add(a));
    CHECK(world.add(b));
    CHECK(world.add(j));
    CHECK_FALSE(world.add(j));
    CHECK(world.bodies().size() == 2);
    CHECK(world.joints().size() == 1);
}

TEST_CASE("world.h: World::add returns false for a joint without its bodies")
{
    mote::World<> world({ 0.0f, 0.0f });
    mote::Body a, b;
    mote::Joint j(a, b, { 0.0f, 0.0f });

    CHECK_FALSE(world.add(j));
    world.add(a);
    CHECK_FALSE(world.add(j));
    world.add(b);
    CHECK(world.add(j));
}

TEST_CASE("world.h: World::remove a body with its contacts and joints")
{
    mote::World<> world({ 0.0f, 0.0f });
    mote::Body a({ 1.0f, 1.0f }, 1.0f);
    mote::Body b({ 1.0f, 1.0f }, 1.0f);
    mote::Body c({ 1.0f, 1.0f }, 1.0f);
    mote::Joint ab(a, b, { 0.0f, 0.0f });
    mote::Joint bc(b, c, { 0.0f, 0.0f });

    world.add(a);
    world.add(b);
    world.add(c);
    world.add(ab);
    world.add(bc);
    world.step(0.0f);
    REQUIRE(world.arbiters().size() == 3);

    CHECK(world.remove(a));
    CHECK(world.bodies().size() == 2);
    REQUIRE(world.arbiters().size() == 1);
    CHECK(world.arbiters()[0].body1 == &b);
    CHECK(world.arbiters()[0].body2 == &c);
    REQUIRE(world.joints().size() == 1);
    CHECK(world.joints()[0] == &bc);

    CHECK_FALSE(world.remove(a));
}

TEST_CASE("world.h: World::remove a joint")
{
    mote::World<> world({ 0.0f, 0.0f });
    mote::Body a, b;
    mote::Joint j(a, b, { 0.0f, 0.0f });
    world.add(a);
    world.add(b);
    world.add(j);

    CHECK(world.remove(j));
    CHECK(world.joints().empty());
    CHECK(world.bodies().size() == 2);
    CHECK_FALSE(world.remove(j));
}

TEST_CASE("world.h: World::dropped_arbiters")
{
    // 4 overlapping bodies are 6 contacts
    mote::World<4, 1, 2> world({ 0.0f, 0.0f });
    std::array<mote::Body, 4> bodies;
    for (auto& body : bodies) {
        body.shape = {
            { 1.0f, 1.0f },
            1.0f
        };
        world.add(body);
    }

    world.step(0.0f);
    CHECK(world.arbiters().size() == 2);
    CHECK(world.dropped_arbiters() == 4);

    for (std::size_t i = 2; i < bodies.size(); ++i)
        bodies[i].position = { 10.0f * static_cast<float>(i), 0.0f };
    world.step(0.0f);
    CHECK(world.arbiters().size() == 1);
    CHECK(world.dropped_arbiters() == 0);
}

TEST_CASE("world.h: World::settings are separate for each world")
{
    mote::World<> a({ 0.0f, 0.0f });
    mote::World<> b({ 0.0f, 0.0f });
    a.settings.warm_starting = false;
    CHECK_FALSE(a.settings.warm_starting);
    CHECK(b.settings.warm_starting);
}

TEST_CASE("world.h: World::step skips a joint between two immovable bodies")
{
    mote::World<> world({ 0.0f, -10.0f });
    mote::Body a;
    mote::Body b;
    b.is_kinematic = true;
    b.velocity = { 1.0f, 0.0f };
    mote::Joint j(a, b, { 0.0f, 0.0f });
    world.add(a);
    world.add(b);
    world.add(j);
    world.step(1.0f / 60.0f);

    CHECK(a.position.x == 0.0f);
    CHECK(b.velocity.x == 1.0f);
}

TEST_CASE("world.h: World::step erases the contact of two bodies made static")
{
    mote::World<> world({ 0.0f, 0.0f });
    mote::Body a({ 1.0f, 1.0f }, 1.0f);
    mote::Body b;
    world.add(a);
    world.add(b);
    world.step(0.0f);
    REQUIRE(world.arbiters().size() == 1);

    a.shape = mote::Shape({ 1.0f, 1.0f });
    world.step(0.0f);
    CHECK(world.arbiters().empty());
}
