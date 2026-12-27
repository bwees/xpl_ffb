#include "stored_state.hpp"

#include <cstddef>
#include <cstring>
#include <type_traits>

namespace ffb {
namespace {

constexpr uint32_t kMagic = 0x31424646;

static_assert(std::is_trivially_copyable_v<StoredImage>);

uint32_t crc32(const uint8_t* data, size_t size) {
  uint32_t crc = 0xFFFFFFFF;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc >> 1) ^ ((crc & 1) ? 0xEDB88320 : 0);
    }
  }
  return ~crc;
}

uint32_t checksumOf(const StoredImage& image) {
  return crc32(reinterpret_cast<const uint8_t*>(&image), offsetof(StoredImage, checksum));
}

}  // namespace

StoredImage toImage(const StoredState& state) {
  StoredImage image{kMagic, sizeof(StoredImage), state, 0};
  image.checksum = checksumOf(image);
  return image;
}

const StoredState* stateOf(const StoredImage& image) {
  if (image.magic != kMagic || image.size != sizeof(StoredImage) || image.checksum != checksumOf(image) ||
      !image.state.settings.isValid()) {
    return nullptr;
  }
  return &image.state;
}

}  // namespace ffb
