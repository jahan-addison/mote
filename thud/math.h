/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

/*
 * Derived from box2d-lite:
 *
 * Copyright (c) 2006-2007 Erin Catto http://www.gphysics.com
 *
 * Permission to use, copy, modify, distribute and sell this software
 * and its documentation for any purpose is hereby granted without fee,
 * provided that the above copyright notice appear in all copies.
 * Erin Catto makes no representations about the suitability
 * of this software for any purpose.
 * It is provided "as is" without express or implied warranty.
 */

#pragma once

#include <cassert> // for assert
#include <cmath>   // for cos, fabs, sin, sqrt

/****************************************************************************
 * Math
 *
 * Vectors and 2x2 matrices in single precision, since that is what the
 * floating-point unit of most microcontrollers supports.
 *
 *  Example:
 *
 *    thud::Mat22 quarter_turn(thud::k_pi / 2.0f);
 *    thud::Vec2 right(1.0f, 0.0f);
 *
 *    quarter_turn * right; // (0, 1)
 *
 ****************************************************************************/

namespace thud {

inline constexpr float k_pi = 3.14159265358979323846264f;

/**
 * @brief Two-component vector, such as a position, velocity, or force
 */
struct Vec2
{
    constexpr Vec2() = default;
    constexpr Vec2(float x_, float y_)
        : x(x_)
        , y(y_)
    {
    }

    constexpr void set(float x_, float y_)
    {
        x = x_;
        y = y_;
    }

    constexpr Vec2 operator-() const { return { -x, -y }; }

    constexpr void operator+=(Vec2 const& v)
    {
        x += v.x;
        y += v.y;
    }

    constexpr void operator-=(Vec2 const& v)
    {
        x -= v.x;
        y -= v.y;
    }

    constexpr void operator*=(float a)
    {
        x *= a;
        y *= a;
    }

    float length() const { return std::sqrt(x * x + y * y); }

    float x{ 0.0f };
    float y{ 0.0f };
};

/**
 * @brief 2x2 matrix in columns, which rotates a vector from a body to the world
 *
 * A rotation by an angle in radians is:
 *
 *   col1 = (cos, sin)    col2 = (-sin, cos)
 *
 * Its transpose is the opposite rotation, from the world to the body.
 */
struct Mat22
{
    constexpr Mat22() = default;
    explicit Mat22(float angle)
    {
        float c = std::cos(angle);
        float s = std::sin(angle);
        col1 = { c, s };
        col2 = { -s, c };
    }
    constexpr Mat22(Vec2 const& col1_, Vec2 const& col2_)
        : col1(col1_)
        , col2(col2_)
    {
    }

    constexpr Mat22 transpose() const
    {
        return {
            { col1.x, col2.x },
            { col1.y, col2.y }
        };
    }

    Mat22 invert() const
    {
        float a = col1.x;
        float b = col2.x;
        float c = col1.y;
        float d = col2.y;
        float det = a * d - b * c;
        assert(det != 0.0f);
        det = 1.0f / det;
        return {
            { det * d,  -det * c },
            { -det * b, det * a  }
        };
    }

    Vec2 col1;
    Vec2 col2;
};

// products

constexpr float dot(Vec2 const& a, Vec2 const& b)
{
    return a.x * b.x + a.y * b.y;
}

constexpr float cross(Vec2 const& a, Vec2 const& b)
{
    return a.x * b.y - a.y * b.x;
}

constexpr Vec2 cross(Vec2 const& a, float s)
{
    return { s * a.y, -s * a.x };
}

constexpr Vec2 cross(float s, Vec2 const& a)
{
    return { -s * a.y, s * a.x };
}

// operators

constexpr Vec2 operator+(Vec2 const& a, Vec2 const& b)
{
    return { a.x + b.x, a.y + b.y };
}

constexpr Vec2 operator-(Vec2 const& a, Vec2 const& b)
{
    return { a.x - b.x, a.y - b.y };
}

constexpr Vec2 operator*(float s, Vec2 const& v)
{
    return { s * v.x, s * v.y };
}

constexpr Vec2 operator*(Mat22 const& A, Vec2 const& v)
{
    return { A.col1.x * v.x + A.col2.x * v.y, A.col1.y * v.x + A.col2.y * v.y };
}

constexpr Mat22 operator+(Mat22 const& A, Mat22 const& B)
{
    return { A.col1 + B.col1, A.col2 + B.col2 };
}

constexpr Mat22 operator*(Mat22 const& A, Mat22 const& B)
{
    return { A * B.col1, A * B.col2 };
}

// absolute value, sign, and range

inline float abs_val(float a)
{
    return std::fabs(a);
}

inline Vec2 abs_val(Vec2 const& a)
{
    return { std::fabs(a.x), std::fabs(a.y) };
}

inline Mat22 abs_val(Mat22 const& A)
{
    return { abs_val(A.col1), abs_val(A.col2) };
}

constexpr float sign(float x)
{
    return x < 0.0f ? -1.0f : 1.0f;
}

constexpr float min_val(float a, float b)
{
    return a < b ? a : b;
}

constexpr float max_val(float a, float b)
{
    return a > b ? a : b;
}

constexpr float clamp(float a, float low, float high)
{
    return max_val(low, min_val(a, high));
}

} // namespace thud
