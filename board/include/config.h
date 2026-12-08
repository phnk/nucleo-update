#pragma once

#include <cstdint>

constexpr int PERIOD_MS = 10;
static_assert(10 % PERIOD_MS == 0);

constexpr bool DEGRADE_FIRST = true;

constexpr std::uint32_t DELTA_MAX_US_1V4 = 1000000;
constexpr std::uint32_t DELTA_MAX_US_1V9 = 1000000;
