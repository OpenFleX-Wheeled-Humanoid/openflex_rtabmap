// Copyright 2026 OpenFlex contributors
// Licensed under the Apache License, Version 2.0.
//
// RTAB-Map package note: in WS5 this critic wrapped Nav2's PathAlignCritic only
// to report path-occupancy diagnostics into the MPPI decision trace. The trace
// (a navigation logging feature) is not part of this package, so the critic is
// now exactly the upstream PathAlignCritic. The class name stays because
// nav2_mppi.yaml configures "TracedPathAlignCritic"; scores are unchanged
// (WS5 always delegated scoring to PathAlignCritic::score).

#include "nav2_mppi_controller/critics/path_align_critic.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace mppi::critics
{
class TracedPathAlignCritic : public PathAlignCritic
{
};
}  // namespace mppi::critics

PLUGINLIB_EXPORT_CLASS(mppi::critics::TracedPathAlignCritic, mppi::critics::CriticFunction)
