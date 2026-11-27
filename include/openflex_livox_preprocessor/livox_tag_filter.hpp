#pragma once

#include <cstdint>

namespace openflex_livox_preprocessor
{

// Livox Mid-360/Mid-360S tag layout:
// bits 0-1: adjacent-object glue confidence
// bits 2-3: rain/fog/dust confidence
// bits 4-5: other return-property confidence
// bits 6-7: reserved
inline bool livox_tag_is_usable(const std::uint8_t tag)
{
  const auto spatial_confidence = tag & 0x03U;
  const auto particle_confidence = (tag >> 2U) & 0x03U;
  const auto other_confidence = (tag >> 4U) & 0x03U;
  const auto reserved = (tag >> 6U) & 0x03U;
  return spatial_confidence <= 1U && particle_confidence <= 1U &&
         other_confidence <= 1U && reserved == 0U;
}

}  // namespace openflex_livox_preprocessor
