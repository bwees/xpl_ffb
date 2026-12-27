#pragma once

#include "stored_state.hpp"

namespace flash_store {

void loadInto(ffb::StoredState& state);

// Stops both cores for less than 0.5 s. The motors must be off.
void save(const ffb::StoredState& state);

}  // namespace flash_store
