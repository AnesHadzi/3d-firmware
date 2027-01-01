#pragma once
#include <cstdint>
#include <vector>
#include "common/config.hpp"
#include "geometry/camera_model.hpp"
#include "geometry/ply.hpp"
#include "laser/peaks.hpp"
#include "turntable/rigid.hpp"
namespace scanner {
struct DiscLines { std::vector<uint8_t> cam0, cam1; };   // per line of the picture: 1 = it shows the empty disc or something beyond the crop
// From the pairs of one picture as build_profile gives them (rig frame, nothing dropped yet). A pair far below the disc top, inside the
// disc, is a wrong one (reflection): its lines are not marked, what they show is not known.
DiscLines disc_lines(const std::vector<ProfilePoint>& pairs, const StereoModel& m, const Rigid& tt_from_rig, const TurntableConfig& t, LineAxis axis, size_t lines0, size_t lines1);
}
