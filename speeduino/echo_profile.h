#pragma once
#include <stdint.h>

// Page 10 contains shared bytes: mask only the retired enable flags.
constexpr uint8_t echoMaskPage10(uint16_t offset, uint8_t value) noexcept {
  return offset == 8U ? (uint8_t)(value & 0xFBU)
       : offset == 149U ? (uint8_t)(value & 0x7EU)
       : offset == 173U ? (uint8_t)(value & 0xBFU) : value;
}
// The high pulse length is latched at its start; a live duty change must not
// shorten/underflow the complementary off period. Called only for partial duty.
constexpr uint16_t echoVvtLowTicks(uint16_t period, uint16_t latchedHigh, uint16_t target) noexcept {
  return (latchedHigh > 0U && latchedHigh < period) ? period - latchedHigh
       : (target > 0U && target < period) ? period - target : 1U;
}
