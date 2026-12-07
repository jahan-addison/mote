/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#include <doctest/doctest.h>

#include <thud/static_vector.h>

using Vector = thud::Static_Vector<int, 3>;

TEST_CASE("static_vector.h: Static_Vector::push_back")
{
    Vector v;
    CHECK(v.empty());
    CHECK(v.push_back(1));
    CHECK(v.push_back(2));
    CHECK(v.push_back(3));
    CHECK(v.full());
    CHECK_FALSE(v.push_back(4));
    CHECK(v.size() == 3);
    CHECK(v[2] == 3);
}

TEST_CASE("static_vector.h: Static_Vector::insert")
{
    Vector v;
    CHECK(v.insert(v.begin(), 3));
    CHECK(v.insert(v.begin(), 1));
    CHECK(v.insert(v.begin() + 1, 2));
    CHECK_FALSE(v.insert(v.begin(), 0));
    CHECK(v[0] == 1);
    CHECK(v[1] == 2);
    CHECK(v[2] == 3);
}

TEST_CASE("static_vector.h: Static_Vector::erase")
{
    Vector v;
    v.push_back(1);
    v.push_back(2);
    v.push_back(3);
    auto const* it = v.erase(v.begin());
    CHECK(*it == 2);
    CHECK(v.size() == 2);
    it = v.erase(v.begin() + 1);
    CHECK(it == v.end());
    CHECK(v[0] == 2);
}

TEST_CASE("static_vector.h: Static_Vector::swap_erase")
{
    Vector v;
    v.push_back(1);
    v.push_back(2);
    v.push_back(3);
    auto const* it = v.swap_erase(v.begin());
    CHECK(*it == 3);
    CHECK(v.size() == 2);
    CHECK(v[1] == 2);
    it = v.swap_erase(v.begin() + 1);
    CHECK(it == v.end());
}

TEST_CASE("static_vector.h: Static_Vector::clear")
{
    Vector v;
    v.push_back(1);
    v.clear();
    CHECK(v.empty());
    CHECK(v.begin() == v.end());
}
