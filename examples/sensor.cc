/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#include <algorithm>   // for any_of
#include <cstdio>      // for printf
#include <mote/mote.h> // for World, Body, Arbiter

using World = mote::World<8, 1, 16>;

bool are_touching(World const& world, mote::Body const& a, mote::Body const& b)
{
    auto const& arbiters = world.arbiters();
    return std::any_of(
        arbiters.begin(), arbiters.end(), [&](mote::Arbiter const& arbiter) {
            return (arbiter.body1 == &a and arbiter.body2 == &b) or
                   (arbiter.body1 == &b and arbiter.body2 == &a);
        });
}

// A player slides along the floor, and collects a coin without slowing down.
int main()
{
    World world({ 0.0f, -10.0f });

    mote::Body floor({ 20.0f, 1.0f });
    floor.friction = 0.0f;

    mote::Body player({ 1.0f, 1.0f }, 1.0f);
    player.position = { -4.0f, 1.0f };
    player.velocity = { 4.0f, 0.0f };

    mote::Body coin({ 0.5f, 0.5f });
    coin.position = { 0.0f, 1.0f };
    coin.is_sensor = true;

    world.add(floor);
    world.add(player);
    world.add(coin);

    for (int i = 0; i < 120; ++i) {
        world.step(1.0f / 60.0f);
        if (are_touching(world, player, coin)) {
            world.remove(coin);
            std::printf("collected the coin at x = %.2f\n",
                static_cast<double>(player.position.x));
        }
    }

    std::printf("the player is at x = %.2f, with a velocity of %.2f\n",
        static_cast<double>(player.position.x),
        static_cast<double>(player.velocity.x));
}
