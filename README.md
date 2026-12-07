# thud

thud is a tiny 2D physics engine for microcontrollers, derived from [box2d-lite](https://github.com/erincatto/box2d-lite). It is header-only, supports C++17 and later, and never allocates memory.

It began as the physics engine of [pulse2d](https://github.com/jahan-addison/pulse2d), my game engine for the Teensy 4.1.

## Build

```bash
cmake -Bbuild -DCMAKE_BUILD_TYPE=Debug -DUSE_SANITIZER="Address;Undefined"
cmake --build build
```

Run the test suite, as C++17 and C++20:

```bash
./build/test_suite
./build/test_suite_cpp20
```
