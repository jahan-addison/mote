/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#include <doctest/doctest.h> // for TEST_CASE, CHECK

#include <thud/thud.h>

TEST_CASE("thud.h: language standard")
{
#if defined(_MSVC_LANG)
    CHECK(_MSVC_LANG == THUD_TEST_STANDARD);
#else
    CHECK(__cplusplus == THUD_TEST_STANDARD);
#endif
}
