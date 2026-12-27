#pragma once

// Code that core 1 runs each tick stays in RAM, so that a flash cache miss cannot make the loop late.
#ifdef ARDUINO_ARCH_RP2040
#define FFB_HOT __attribute__((section(".time_critical.ffb")))
#else
#define FFB_HOT
#endif
