/**
 * @file        tests/unit/net/rich_value_test.cpp
 * @brief       Values a title states in its presence
 *
 * @copyright   Copyright (c) 2026 Ryan Fisher <ryanfisher099@gmail.com>
 *              All rights reserved.
 *
 * @license     BSD 3-Clause License
 *              See LICENSE file in the project root for full license text.
 */

#include <catch2/catch_test_macros.hpp>

#include <cstdint>
#include <vector>

#include <rex/net/rexnet.h>

using rex::net::RexNet;

TEST_CASE("rich values: finds the value of a key", "[net][presence]") {
  const std::vector<std::uint8_t> rich{2, 0x01, 0x00, 1, 1, 0x05, 0x04, 0xFF, 2, 3, 7, 8, 9};
  CHECK(RexNet::FindRichValue(rich, 0x0001) == std::vector<std::uint8_t>{5});
  CHECK(RexNet::FindRichValue(rich, 0xFF04) == std::vector<std::uint8_t>{7, 8, 9});
  CHECK_FALSE(RexNet::FindRichValue(rich, 0x0002).has_value());
}

TEST_CASE("rich values: a blob that ends early has no value", "[net][presence]") {
  CHECK_FALSE(RexNet::FindRichValue({}, 1).has_value());
  CHECK_FALSE(RexNet::FindRichValue({1, 0x01, 0x00, 1}, 1).has_value());
  CHECK_FALSE(RexNet::FindRichValue({1, 0x01, 0x00, 1, 4, 1, 2}, 1).has_value());
}
