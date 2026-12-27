#pragma once

#include <pico/critical_section.h>

// A value that one core writes and the other core reads as one unit.
template <typename Value>
class Shared {
 public:
  Shared() { critical_section_init(&lock_); }

  void write(const Value& value) {
    critical_section_enter_blocking(&lock_);
    value_ = value;
    critical_section_exit(&lock_);
  }

  Value read() {
    critical_section_enter_blocking(&lock_);
    const Value value = value_;
    critical_section_exit(&lock_);
    return value;
  }

 private:
  critical_section_t lock_;
  Value value_{};
};
