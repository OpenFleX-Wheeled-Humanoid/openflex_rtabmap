#pragma once

#include <cmath>

namespace openflex_livox_preprocessor
{

inline bool is_obstacle_height(double z, double minimum, double maximum) noexcept
{
  return std::isfinite(z) && z >= minimum && z <= maximum;
}

}  // namespace openflex_livox_preprocessor
