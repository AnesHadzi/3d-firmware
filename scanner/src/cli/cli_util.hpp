#pragma once
// Helpers shared by the CLI commands.
#include <filesystem>
#include <functional>
#include <map>
#include <string>
#include <utility>
#include <vector>
#include "common/config.hpp"
#include "laser/peaks.hpp"
#include "storage/session.hpp"
namespace scanner {
class CaptureController;
struct Hardware;

struct PairDir { std::filesystem::path dir; FrameType type = FrameType::Calib; int step = -1, index = 0, number = 0; };
// Pair folders NNNN_<type>[_stepKKK]_<index> of a session, sorted by NNNN. Other entries are ignored.
std::vector<PairDir> list_pairs(const std::filesystem::path& session);
// laser_on / laser_off folders grouped by step, then index. The newest laser_on per (step, index) wins; its laser_off
// must belong to the same stop-set run (contiguous block of that step's folders) and come after it. If that index has
// a laser_off only in another run (partly failed re-take), the index is dropped with a warning. `off` is empty if the
// index has no laser-off pair at all.
struct StopPair { std::filesystem::path on, off; };
std::map<int, std::map<int, StopPair>> group_stops(const std::vector<PairDir>& pairs);
// Peaks of one laser-on/off pair for cam0 and cam1.
std::pair<Peaks, Peaks> stop_peaks(const StopPair& sp, const Config& cfg);

std::filesystem::path laser_axis_file(const Config& cfg);   // <calib_dir>/laser_axis.json (learned by scans)
std::filesystem::path calib_file(const Config& cfg);   // <calib_dir>/calib.json
std::string local_stamp(const char* strftime_fmt);
void write_text_file(const std::filesystem::path& file, const std::string& text);   // throws CaptureError
// Adds "camera_ids": {"cam0": id0, "cam1": id1} to session.json if absent; warns if it differs.
void record_camera_ids(const std::filesystem::path& session_dir, const std::string& id0, const std::string& id1);
// Opens the hardware, starts both cameras and runs body with the controller. Every exit switches laser and LED
// off, stops the PWM (also on SIGINT/SIGTERM/SIGHUP/SIGQUIT) and warns if the PWM channel is still enabled afterwards.
void with_capture(const Config& cfg, const CaptureConfig& cap,
                  const std::function<void(CaptureController&, Hardware&)>& body,
                  const std::function<void()>& on_stop = {});   // on_stop: runs after the all-off on every exit, also on a signal (scan: servo to center)
}  // namespace scanner
