# Mote

`Mote` is a tiny 2D physics engine for microcontrollers, derived from [box2d-lite](https://github.com/erincatto/box2d-lite). It's header-only and supports C++17 and later, with no heap, exceptions, RTTI, or dependencies.

I wrote it for [pulse2d](https://github.com/jahan-addison/pulse2d), my game engine for the Teensy 4.1. Check out the pilot, too, a real 2d spaceshooter game using the physics engine: [asterisk](https://github.com/jahan-addison/asterisk).

## The Library

A rigid body engine with boxes, joints, sensors, and kinematic bodies:

```cpp
#include <Arduino.h>
#include <mote/mote.h>

// up to 8 bodies, 2 joints, and 16 contacts
mote::World<8, 2, 16> world({ 0.0f, -10.0f });

mote::Body ground({ 10.0f, 1.0f });   // immovable
mote::Body box({ 1.0f, 1.0f }, 2.0f); // 2 kg

void setup()
{
    box.position = { 0.0f, 3.0f };

    world.add(ground);
    world.add(box);
}

void loop()
{
    world.step(1.0f / 60.0f);
    delay(1000 / 60);
}
```

Here, the `box` falls and comes to rest on the `ground`.

```
mote/
├── mote.h            Includes the library
├── math.h            Vec2, Mat22
├── static_vector.h   Fixed-capacity storage
├── settings.h        Solver settings
├── body.h
├── collide.h         Contact points between two boxes
├── arbiter.h         Contacts and their impulses
├── joint.h
└── world.h
```

## Installation

With [CPM](https://github.com/cpm-cmake/CPM.cmake):

```cmake
cpmaddpackage("gh:jahan-addison/mote@0.2.0")
target_link_libraries(my_game PRIVATE mote::mote)
```

Alternatively, copy the single header, [single_include/mote/mote.h](single_include/mote/mote.h), into your project.


## Box2D-lite modified for embedded devices

Box2D-lite is a minimal rigid body physics engine by Erin Catto, from his GDC 2006 presentation. It solves contacts and joints with sequential impulses over a fixed timestep, and caches contacts between steps, which makes it well-suited for embedded devices.

What's different in Mote:

* **No heap allocation** - `std::vector` and `std::map` are replaced with fixed-capacity storage, sized by the template parameters of `World`
* **Sensors** - non-solid bodies that detect overlaps, see [Sensors](#sensors)
* **Kinematic bodies** - bodies that move by their velocity only, such as bullets
* **Removing bodies** - `World::remove` removes a single body with its contacts and joints, such as a bullet that left the screen
* **Two-stage broad phase** - most pairs of bodies are rejected before the full collision test, see [Broad phase](#broad-phase)
* **Solver settings** - each world has its settings, rather than one set for the whole program

## Bodies

A `Body` is a solid rectangle, the only shape the engine supports. You describe its size with the full width and height of the box.

```
{ 1.0, 1.0 }      { 4.0, 0.5 }
+----------+      +------------------+
|          |      |     4 x 0.5      |
|  1 x 1   |      +------------------+
|          |
+----------+
```

A `Body` without a mass is immovable. Use this for walls, floors, and any fixed platform:

```cpp
mote::Body floor({ 5.0f, 0.5f });
floor.position = { 0.0f, -4.0f };
```

To make a body respond to gravity and collisions, give it a mass in kg:

```cpp
mote::Body box({ 1.0f, 1.0f }, 2.0f); // 1 x 1, 2 kg
box.position = { 0.0f, 3.0f };
```

To change the size or mass of a body later, set its `shape`:

```cpp
box.shape = { { 2.0f, 1.0f }, 4.0f }; // 2 x 1, 4 kg
```

To push a body, use `add_force`. Forces are cleared at the end of each step, so for a continuous push, like a thruster, call it before every step:

```cpp
box.add_force({ 5.0f, 0.0f });
```

Or set the velocity, for something immediate like a jump:

```cpp
box.velocity = { 0.0f, 6.0f }; // 6 units per second, up
```

`friction` controls how much a body resists sliding against another. `0.0` is ice, `1.0` is a rough grip, and the default is `0.2`:

```cpp
box.friction = 0.8f;
```

## World

A `World` has every body, joint, and contact of the simulation, and runs the solver each step.

```cpp
mote::World<> world({ 0.0f, -10.0f }); // gravity
```

Its capacities are template parameters. The default, `World<>`, is 64 bodies, 32 joints, and 64 contacts.

Register every body and joint with `add`, then call `step` once per frame:

```cpp
world.add(floor);
world.add(box);

// inside your game loop:
world.step(1.0f / 60.0f);
```

`add` returns `false` when the world is full. When there are more contacts than the world has room for, the rest are dropped, and `dropped_arbiters()` is how many.

**Note**: Use a fixed timestep, such as `1/60`. With a variable timestep, objects can tunnel through thin walls at low frame rates.

**Note**: A world does not copy your bodies and joints, so they **must** outlive the world.

Each `step` has 5 stages:

```
1. broad phase         find the bodies that touch
2. integrate forces    add gravity and forces to velocity
3. pre-step            prepare the contacts and joints for the solver
4. apply impulses x N  correct the velocity, where N is the solver iterations
5. integrate velocity  move the bodies, and clear their forces
```

After a step, `arbiters()` has each pair of bodies in contact:

```cpp
for (auto const& arbiter : world.arbiters()) {
    // arbiter.body1 and arbiter.body2 are the bodies that touch
    // arbiter.num_contacts is 1 or 2
    // arbiter.contacts[0].normal is the direction from body1 to body2
}
```

Use `remove` for a single body, which also removes its joints, or `clear` to remove everything when changing scenes:

```cpp
world.remove(box);
world.clear();
```

### Settings

The solver makes 10 passes per step. More passes make stacked objects more stable, at a higher CPU cost:

```cpp
world.settings.iterations = 5;
```

There are 3 more settings, which are on by default and useful to turn off while debugging:

* `accumulate_impulses` - limits the total impulse of a step, rather than of each pass
* `warm_starting` - starts the solver from the last step's impulses, which keeps stacks still
* `position_correction` - pushes overlapping bodies apart, and pulls drifting joints together

## Joints

A `Joint` pins two bodies together at a point in the world, so they can swing but not drift apart.

Create one with the bodies and the anchor point, then add the joint to the world after its bodies:

```cpp
mote::Joint hinge(floor, box, { 0.0f, 1.0f }); // pinned at (0, 1)
world.add(hinge);
```

2 fields control how the joint feels:

* `bias_factor` - how much drift is corrected each step, from 0 to 1. Higher is stiffer, and the default is `0.2`
* `softness` - adds some give, like a spring. The default, `0.0`, is rigid

```cpp
hinge.bias_factor = 0.3f;
hinge.softness = 0.01f;
```

## Sensors

A sensor is a non-solid body that detects overlaps. Other bodies pass through it freely, but the overlap is still in `world.arbiters()`.

```cpp
mote::Body coin;
coin.position = { 2.0f, 0.0f };
coin.is_sensor = true;
world.add(coin);
```

Then, after each step:

```cpp
for (auto const& arbiter : world.arbiters())
    if (arbiter.body1 == &coin or arbiter.body2 == &coin)
        collected = true;
```

Sensors are useful anywhere you need a trigger with no physics effect:

* **Pickups** - coins, health packs, and powerups the player walks through
* **Damage zones** - lava floors, spike pits, and enemy auras
* **Level triggers** - an invisible boundary the player crosses
* **Detection** - the range where an enemy notices the player

Sensors also detect walls and floors.

## Broad phase

The broad phase decides which bodies are close enough for the full collision test, the separating axis theorem (SAT). Box2D-lite runs the SAT on every pair. By checking the pairs in two stages, we skip it for most of them.

**Stage 1 - AABB prefilter**

Two walls are never tested against each other. For the other pairs, we compare the axis-aligned bounding box (AABB) around each body, which for a rotated body is:

```
half_extent_x = hx|cosθ| + hy|sinθ|
half_extent_y = hx|sinθ| + hy|cosθ|
```

There are no false negatives, and a false positive falls through to the SAT.

**Stage 2 - SAT**

Only pairs with overlapping AABBs reach `collide`. When it finds contacts, the pair's arbiter is added, or updated with the impulses of the last step. Otherwise, the arbiter is removed.

## Examples

There are 3 examples in [examples/](examples):

* [falling_box.cc](examples/falling_box.cc) - a box falls and comes to rest on the floor
* [stack.cc](examples/stack.cc) - a stack of boxes stands, until a heavy box knocks it over
* [sensor.cc](examples/sensor.cc) - a player collects a coin

After a [build](#build), run one with `./build/examples/falling_box`.

## Build

You only need to build Mote to run its tests and examples:

```bash
cmake -Bbuild -DCMAKE_BUILD_TYPE=Debug -DUSE_SANITIZER="Address;Undefined"
cmake --build build
./build/test_suite
./build/test_suite_cpp20
```

### Single header

After you change the library, update the single header:

```bash
cmake --build build --target single_header
```

The header is generated with [amalgamate.py](scripts/amalgamate/amalgamate.py), and CI **fails** if it's out of date.

### Tests

The tests are in [test/](test), and run twice, as C++17 in `test_suite` and as C++20 in `test_suite_cpp20`.

They check the math, the contacts between boxes, and the simulation itself, such as that a box does not sink through the floor and a joint holds its bodies together. In addition, they check what happens when a world is full, or a body is removed with its contacts and joints.

In CI, the tests run on Linux and macOS with sanitizers or Valgrind, which fail on memory errors and undefined behavior.

### Embedded builds

CI also compiles the library for 3 processors, the Cortex-M7 (the Teensy 4.1), Cortex-M4F, and Cortex-M0+. The build **fails** if the library uses:

* **The heap** - `new`, `delete`, `malloc`, or `free`
* **Exceptions or RTTI** - `throw`, `typeid`, or `dynamic_cast`
* **Double-precision math** - a `double` is slow without hardware support, so everything is a `float`

Exceptions, RTTI, and implicit conversions to `double` are compiler errors. Otherwise, the `forbidden symbols` step prints the function that was used, such as `malloc`, or `__aeabi_dmul` for a `double` multiplication.

**Note**: The embedded builds are only compiled, not run.

## License

MIT

Box2D-lite is by Erin Catto, and its license is included in [LICENSE](LICENSE).
