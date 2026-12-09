/*****************************************************************************
 * Copyright (c) 2026 Jahan Addison
 * License: MIT
 *
 * See the LICENSE file in the project root for the full text.
 ****************************************************************************/

#include <doctest/doctest.h> // for TEST_CASE, CHECK

#include <mote/mote.h>

TEST_CASE("mote.h: language standard")
{
#if defined(_MSVC_LANG)
    CHECK(_MSVC_LANG == MOTE_TEST_STANDARD);
#else
    CHECK(__cplusplus == MOTE_TEST_STANDARD);
#endif
}
