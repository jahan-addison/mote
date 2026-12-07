/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#include <array>       // for array
#include <cstddef>     // for size_t
#include <cstdio>      // for printf
#include <thud/thud.h> // for World, Body

using Stack = std::array<thud::Body, 5>;

void print(char const* title, Stack const& stack)
{
    std::printf("%s\n", title);
    for (auto const& box : stack)
        std::printf("  (%.2f, %.2f)\n",
            static_cast<double>(box.position.x),
            static_cast<double>(box.position.y));
}

// A stack of boxes stands for 5 seconds, until a heavy box knocks it over.
int main()
{
    thud::World<8, 1, 32> world({ 0.0f, -10.0f });

    thud::Body floor({ 40.0f, 1.0f });
    world.add(floor);

    Stack stack;
    for (std::size_t i = 0; i < stack.size(); ++i) {
        stack[i].shape = {
            { 1.0f, 1.0f },
            1.0f
        };
        stack[i].position = { 0.0f, 1.0f + static_cast<float>(i) };
        world.add(stack[i]);
    }

    for (int i = 0; i < 300; ++i)
        world.step(1.0f / 60.0f);
    print("standing:", stack);

    thud::Body heavy({ 1.0f, 1.0f }, 20.0f);
    heavy.position = { -6.0f, 3.0f };
    heavy.velocity = { 8.0f, 0.0f };
    world.add(heavy);

    for (int i = 0; i < 300; ++i)
        world.step(1.0f / 60.0f);
    print("knocked over:", stack);
}
