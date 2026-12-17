#pragma once
#include "common/config.hpp"
#include "turntable/dot_table.hpp"
#include "turntable/tracker.hpp"
namespace scanner {
TurntableGeometry geometry_from(const TurntableConfig& c);
TrackParams track_params_from(const TurntableConfig& c);
}  // namespace scanner
