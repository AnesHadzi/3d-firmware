#include <chrono>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <optional>
#include <nlohmann/json.hpp>
#include "calib/calib_file.hpp"
#include "capture/capture_controller.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/pose_scan.hpp"
#include "cli/hardware.hpp"
#include "common/errors.hpp"
#include "turntable/camera_drift.hpp"
#include "turntable/center_offset.hpp"
#include "turntable/pose_measure.hpp"
#include "storage/session.hpp"
#include "turntable/track_config.hpp"
#include "turntable/tracker.hpp"
namespace fs = std::filesystem;
namespace scanner {
// The pose of the disc standing still: laser off, the dots at the turntable exposure and gain, all six values from the tracker,
// the median of the last frames once the disc has stopped moving.
int measure_pose(const Config& cfg, const CalibFile& calib, CaptureController& ctl, const fs::path& out_json, bool hold, const DotLogTo* log, std::optional<double> expect_deg, const Rigid* start, std::vector<DotMeas>* dots) {
  using clock = std::chrono::steady_clock;
  const TurntableConfig& tc = cfg.turntable;
  const Rigid axis_from_rig = calib.turntable->rig_from_axis.inverse();
  TurntableTracker tt(calib.model, calib.turntable->table, axis_from_rig, track_params_from(tc));
  // The table is known up to a quarter turn (four alike index dots): the disc's offset from the motor axis says which one.
  const cv::Vec2d offset = calib.turntable->center_offset_mm;
  if (expect_deg) {
    tt.expect_turn(*expect_deg);
  } else if (tt.set_center_offset(offset); cv::norm(offset) < kMinCenterOffsetMm) {   // then only the previous pose can (the disc turned less than 45 deg since)
    std::printf("pose: WARNING the calibration has no usable disc offset (%.2f mm): the dots can be numbered a quarter turn (90 deg) off; run turntable-calib\n",
                cv::norm(offset));
    if (const auto last = out_json.empty() ? std::nullopt : read_pose_file(out_json)) tt.expect_turn(axis_pose(axis_from_rig, *last).theta_deg);
  }
  PoseCollector col(PoseMeasureParams{tc.pose_frames, tc.pose_still_deg, tc.pose_still_mm, tc.pose_min_arc_deg}, axis_from_rig);
  PoseMeasurement result;
  bool done = false;
  // The file always says what the disc is doing now: ok = still, with the pose; otherwise just not ok (a reader must never
  // take an old pose). Written whole (rename), so a Stop in the middle leaves a complete file.
  const std::optional<Rigid> before = out_json.empty() ? std::nullopt : read_pose_file(out_json);   // the pose of the last measurement
  auto write = [&](const PoseMeasurement& m) {
    if (out_json.empty()) return;
    nlohmann::json j = m.ok ? pose_to_json(m) : nlohmann::json{{"ok", false}, {"frames", m.frames}};
    if (m.ok && before) { const PoseMove mv = pose_move(*before, m.pose); j["moved_deg"] = mv.deg; j["moved_mm"] = mv.mm; }
    std::error_code ec;
    if (out_json.has_parent_path()) fs::create_directories(out_json.parent_path(), ec);
    const fs::path tmp = out_json.string() + ".tmp";
    std::ofstream(tmp) << j.dump(2) << "\n";
    fs::rename(tmp, out_json, ec);
  };
  // The pose from all dots of the window at once, together with camera 1's turn. Only with a dot table that was made the
  // same way: with an older one the turn would make up for the table's error, and the points could come out worse.
  const SolveParams solve = track_params_from(tc).solve;
  auto with_cameras = [&](PoseMeasurement m) {
    if (!calib.turntable->cam1_fitted) return m;
    std::vector<DotMeas> all;
    for (const DotFrame& f : col.sightings()) all.insert(all.end(), f.found.begin(), f.found.end());
    const StationFit s = fit_station(calib.model, calib.turntable->table, all, m.pose, solve);
    if (!s.ok) {
      std::printf("pose: WARNING camera 1's turn could not be measured with these dots: the calibrated cameras are used\n");
      return m;
    }
    m.pose = s.pose; m.cam1_turn = s.cam1_turn; m.rms_px = s.rms_px;
    m.axis = axis_pose(axis_from_rig, m.pose);
    return m;
  };
  write(PoseMeasurement{});
  bool was_ok = false;
  std::optional<StereoPair> still_frame;   // the last frame of the still window, for the picture record of a scan
  const auto t0 = clock::now();
  auto last = t0, last_write = t0;
  auto secs = [&] { return std::chrono::duration<double>(clock::now() - t0).count(); };
  ctl.use_gain(tc.gain);
  {
    const StereoPair snap = ctl.snapshot(false, false);   // laser and LED off; also proves both cameras deliver
    require_frame_size(calib, {snap.f0.img.width, snap.f0.img.height}, {snap.f1.img.width, snap.f1.img.height});
    std::printf("pose: laser off, waiting for the disc to stand still\n");
    std::fflush(stdout);
    ctl.stream([&](StereoPair&& p) {
      const bool acquiring = !tt.locked() && !start;
      const Rigid predicted = tt.locked() || !start ? tt.predict(p.f0.ts_ns) : *start;
      const CamObs d0 = tt.observe(0, p.f0.img, predicted, acquiring), d1 = tt.observe(1, p.f1.img, predicted, acquiring);
      const PoseEstimate e = tt.update(p.f0.ts_ns, predicted, acquiring, d0, d1);
      col.add(e);
      const PoseMeasurement m = col.state();
      if (m.ok) {
        done = true;
        const bool due = !was_ok || std::chrono::duration<double>(clock::now() - last_write).count() >= 0.5;
        if (!hold || due) result = with_cameras(m);
        if (!hold) { if (log) still_frame = std::move(p); return false; }
        // Keeps measuring until it is stopped: the file follows the window, the user's Resume ends this command.
        if (!was_ok) { std::printf("pose: STABLE, the scan can resume\n"); std::fflush(stdout); }
        if (due) { write(result); last_write = clock::now(); }
        was_ok = true;
        return true;
      }
      if (was_ok) { was_ok = false; done = false; write(m); std::printf("pose: the disc moved, waiting for it to stand still\n"); std::fflush(stdout); }
      if (std::chrono::duration<double>(clock::now() - last).count() >= 1.0) {
        last = clock::now();
        if (e.valid)
          std::printf("pose: %d of %d frames, dots %d+%d (%d different over %.0f deg of the ring, need %.0f), rms %.2f px, drift %.3f deg %.2f mm (still: %.2f deg %.2f mm)\n",
                      m.frames, tc.pose_frames, e.n_used[0], e.n_used[1], e.dots, e.arc_deg, tc.pose_min_arc_deg, e.rms_px, m.drift_deg, m.drift_mm,
                      tc.pose_still_deg, tc.pose_still_mm);
        else {
          const auto a = tt.acquire_info();
          std::printf("pose: dots not found (blobs %d/%d, paired %d, ring %d, matched %d): both cameras must see the bevel dots\n", a.blobs0, a.blobs1,
                      a.paired, a.ring, a.matched);
        }
        std::fflush(stdout);
      }
      return hold || secs() <= tc.pose_timeout_s;
    }, /*laser=*/false, tc.exposure_us);
  }
  if (!done) {
    std::cerr << "scanner: pose: the disc did not stand still with its dots found, over at least " << tc.pose_min_arc_deg << " deg of the ring, within " << tc.pose_timeout_s << " s\n";
    return kExitFail;
  }
  if (dots) *dots = col.measurements();
  std::printf("pose: turn %.3f deg, tilt %.3f deg (x %.3f, y %.3f), shift %.3f %.3f %.3f mm; %d frames, drift %.3f deg %.3f mm, spread %.3f deg %.3f mm, rms %.2f px, dots %d+%d (%d different over %.0f deg of the ring)\n",
              result.axis.theta_deg, result.axis.tilt_deg, result.axis.tilt_x_deg, result.axis.tilt_y_deg, result.axis.shift_mm[0],
              result.axis.shift_mm[1], result.axis.shift_mm[2], result.frames, result.drift_deg, result.drift_mm, result.spread_deg,
              result.spread_mm, result.rms_px, result.dots[0], result.dots[1], result.dot_count, result.arc_deg);
  if (calib.turntable->cam1_fitted)
    std::printf("pose: camera 1 stands %.3f deg off its calibration: corrected\n", cv::norm(result.cam1_turn) * 180 / CV_PI);
  else
    std::printf("pose: WARNING the turntable calibration is from an older version: run it again to have the cameras' warming up corrected\n");
  if (!expect_deg && disc_off_its_axis(offset, result.axis.shift_mm))
    std::printf("pose: WARNING the turntable has moved since its calibration (disc center %.1f mm from the axis, calibrated %.1f mm): run the turntable calibration again\n",
                std::hypot(result.axis.shift_mm[0], result.axis.shift_mm[1]), cv::norm(offset));
  if (before) {
    const PoseMove mv = pose_move(*before, result.pose);
    std::printf("pose: moved since the last pose %.3f deg, %.3f mm\n", mv.deg, mv.mm);
  }
  if (log) write_dot_log(log->file, log->run, log->append, dot_sights(turn_cam1(calib.model, result.cam1_turn), calib.turntable->table, result.pose, col.sightings(), solve.rim_samples));
  if (log && calib.turntable->cam1_fitted) {   // test record: how camera 1 stood at every station
    std::ofstream f(log->file.parent_path() / "cameras.csv", log->append ? std::ios::app : std::ios::trunc);
    if (!log->append) f << "run,cam1_turn_x_deg,cam1_turn_y_deg,cam1_turn_z_deg,rms_px\n";
    const cv::Vec3d t = result.cam1_turn * (180 / CV_PI);
    f << log->run << ',' << t[0] << ',' << t[1] << ',' << t[2] << ',' << result.rms_px << '\n';
  }
  if (log && still_frame) {   // test record: the picture pair of this station, next to the dot record
    char name[32];
    std::snprintf(name, sizeof name, "station_%02d", log->run);
    try { write_stereo_png16(log->file.parent_path() / "dot_images", name, *still_frame); }
    catch (const std::exception& e) { std::fprintf(stderr, "pose: warning: pictures not saved: %s\n", e.what()); }
  }
  write(result);
  return kExitOk;
}

int run_pose(const Config& cfg, const fs::path& out_json, bool hold) {
  const fs::path cf = calib_file(cfg);
  if (!fs::exists(cf)) {
    std::cerr << "scanner: pose: " << cf.string() << " not found: run calibrate first\n";
    return kExitNoCalib;
  }
  const CalibFile calib = load_calib(cf);
  if (!calib.turntable) {
    std::cerr << "scanner: pose: no turntable calibration in " << cf.string() << " (run turntable-calib)\n";
    return kExitNoCalib;
  }
  CaptureConfig cap = cfg.capture;
  cap.gain = cfg.turntable.gain;
  int r = kExitFail;
  with_capture(cfg, cap, [&](CaptureController& ctl, Hardware&) { r = measure_pose(cfg, calib, ctl, out_json, hold); });
  return r;
}
}  // namespace scanner
