/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#include <cstdio>      // for printf
#include <thud/thud.h> // for World, Body

// A box falls for 2 seconds, and comes to rest on the floor.
int main()
{
    thud::World<8, 2, 16> world({ 0.0f, -10.0f });

    thud::Body floor({ 10.0f, 1.0f });
    thud::Body box({ 1.0f, 1.0f }, 2.0f);
    box.position = { 0.0f, 3.0f };

    world.add(floor);
    world.add(box);

    for (int i = 1; i <= 120; ++i) {
        world.step(1.0f / 60.0f);
        if (i % 15 == 0)
            std::printf("%.2fs: y = %.2f, %s\n",
                static_cast<double>(i) / 60.0,
                static_cast<double>(box.position.y),
                world.arbiters().empty() ? "falling" : "on the floor");
    }
}
