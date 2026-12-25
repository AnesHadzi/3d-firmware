#pragma once
#include <filesystem>
#include <vector>
#include "turntable/pose_solve.hpp"
// Test record: what every single dot did, to find out why the poses are off.
namespace scanner {
struct DotFrame { std::vector<DotMeas> found, kept; };   // the dots matched in one frame, and those the fit kept
// One dot in one camera: its mean pixel over the frames, how far that is from where the pose puts it (measured minus
// predicted, px), the mean blob area against the predicted one, in how many frames it was found and in how many used.
struct DotSight { int cam = 0, dot = 0; double u = 0, v = 0, du = 0, dv = 0, ratio = 0; int frames = 0, used = 0; };
std::vector<DotSight> dot_sights(const StereoModel& m, const DotTable& table, const Rigid& pose, const std::vector<DotFrame>& frames, int rim_samples);
// CSV: run (the station of a scan, or the frame of the calibration), then the DotSight fields.
void write_dot_log(const std::filesystem::path& f, int run, bool append, const std::vector<DotSight>& rows);
}  // namespace scanner
