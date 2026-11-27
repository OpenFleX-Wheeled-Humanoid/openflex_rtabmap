// Copyright 2026 OpenArmX. Licensed under the Apache License, Version 2.0.
#pragma once
#include <algorithm>
#include <cmath>

namespace openflex_mppi_controller
{
template<typename T>
inline void clampPlanarSpeed(T & vx, T & vy, double maximum)
{
  if (!std::isfinite(maximum) || maximum <= 0.0) {
    return;
  }
  const double speed = std::hypot(static_cast<double>(vx), static_cast<double>(vy));
  if (speed > maximum) {
    const double scale = maximum / speed;
    vx = static_cast<T>(static_cast<double>(vx) * scale);
    vy = static_cast<T>(static_cast<double>(vy) * scale);
  }
}
}
