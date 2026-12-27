#include "flash_store.hpp"

#include <EEPROM.h>
#include <hardware/flash.h>

namespace flash_store {

static_assert(sizeof(ffb::StoredImage) <= FLASH_SECTOR_SIZE);

void loadInto(ffb::StoredState& state) {
  EEPROM.begin(sizeof(ffb::StoredImage));
  static ffb::StoredImage image;
  EEPROM.get(0, image);
  if (const ffb::StoredState* saved = ffb::stateOf(image)) {
    state = *saved;
  }
}

void save(const ffb::StoredState& state) {
  EEPROM.put(0, ffb::toImage(state));
  EEPROM.commit();
}

}  // namespace flash_store
