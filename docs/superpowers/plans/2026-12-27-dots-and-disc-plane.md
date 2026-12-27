# Station Pose From Dots and Laser Disc Plane — Implementation Plan

> **ON HOLD (2026-12-27):** not implemented. Replaced by `2026-12-27-dots-and-machine-axes.md`.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans (or superpowers:subagent-driven-development) to implement this plan task by task. Steps use checkbox (`- [ ]`) syntax.

**Goal:** Measure every station's pose: turn and position from the camera dots (starting at the motor angle), tilt and height from a laser plane on the black disc.

**Architecture:** The high-exposure probe sweep that already runs before each station also gives the disc points. A plane is fitted to them, and the dot pose is solved again with only 3 unknowns (turn, x, y) on that plane. The disc's top plane in the disc frame is calibrated once, at the end of the turntable calibration.

**Tech Stack:** C++20, OpenCV, GoogleTest (`docker/build.sh test`), plain JS web page.

**Spec:** this conversation (2026-12-27). Requirements are copied below.

## Global Constraints

- Paths are relative to `firmware/scanner`.
- Station order: dots (laser off), full sweep (high exposure and gain, points thrown away), limited sweep (normal exposure, points kept).
- ICP is off by default; its code and checkbox stay. The processed view on the PC only removes outliers.
- The dot ring, the beveled edge and the object are not part of the plane fit.
- A bad station is reported, never silently guessed.
- No commits, and no install on the Pi: the user does both or asks for them.
- United States English.

## Review Focus

1. Thin flat object (under 2 mm) covering the disc: its top must not be taken as the disc (height check, warning).
2. Object hiding most of the disc, so the points are a narrow strip: the fit is rejected by the spread check.
3. Tilted arm: the lowered side of the disc must stay inside the laser search area (ROI follows the pose).
4. Old `calib.json` without a disc plane: the scan runs with dot poses and says to run the turntable calibration.
5. No servo (laser sweep off) or `servo_probe_exposure_us` 0: the scan runs with dot poses and says why.

---

### Task 1: Plane fit and 3-unknown pose solve

**Files:**
- Create: `src/turntable/disc_plane.hpp`, `src/turntable/disc_plane.cpp`
- Test: `tests/turntable/test_disc_plane.cpp`
- Modify: `CMakeLists.txt` (add the new source to `scanner_core` if sources are listed one by one)

**Interfaces — produces:**

```cpp
#pragma once
#include <optional>
#include <string>
#include <vector>
#include "geometry/plane.hpp"
#include "turntable/pose_solve.hpp"
namespace scanner {
struct DiscFitParams {
  double radius_mm = 80;      // inside the dot ring and the bevel
  double band_mm = 2;         // around where the disc should be
  double inlier_mm = 0.15;
  double min_spread_mm = 15;  // of the points along their narrower in-plane direction
  double max_deg = 2, max_mm = 0.8;   // against the expected plane, at the disc center
  int min_points = 1000;
};
struct DiscFit { bool ok = false; Plane plane; int points = 0; double spread_mm = 0; std::string why; };
Plane plane_in_rig(const Rigid& pose, const Plane& in_disc);   // pose: rig <- disc
// rough: rig <- disc, good to a degree; in_disc: the disc top in the disc frame. The result is in the rig frame.
DiscFit fit_disc_plane(const std::vector<cv::Vec3d>& rig_pts, const Rigid& rough, const Plane& in_disc, const DiscFitParams& p = {});
// pose tipped and lifted (least turn) so that in_disc lands on in_rig
Rigid onto_plane(const Rigid& pose, const Plane& in_disc, const Plane& in_rig);
// Turn about the plane's normal and shift in the plane only; `on_plane` comes from onto_plane.
PoseSolution solve_in_plane(const StereoModel& m, const DotTable& table, const std::vector<DotMeas>& meas, const Rigid& on_plane,
                            const Plane& in_disc, const SolveParams& p);
}
```

- [ ] **Step 1: Write the failing tests**

```cpp
#include <gtest/gtest.h>
#include <random>
#include "turntable/disc_plane.hpp"
#include "turntable/rig_fixture.hpp"
using namespace scanner;
namespace {
const Plane kTop{{0, 0, 1}, 0, 0, 0};
double deg_between(const cv::Vec3d& a, const cv::Vec3d& b) { return std::acos(std::min(1.0, a.dot(b))) * 180 / CV_PI; }
// disc points with noise, and the walls of a box standing on the disc
std::vector<cv::Vec3d> disc_and_box(const Rigid& T, double r_in, double z_disc = 0) {
  std::mt19937 g(1);
  std::uniform_real_distribution<double> u(-80, 80), h(0, 30);
  std::normal_distribution<double> n(0, 0.05);
  std::vector<cv::Vec3d> P;
  while (P.size() < 4000) { const double x = u(g), y = u(g); if (std::hypot(x, y) < 80 && std::hypot(x, y) > r_in) P.push_back(T * cv::Vec3d(x, y, z_disc + n(g))); }
  for (int i = 0; i < 2000; ++i) P.push_back(T * cv::Vec3d(20, u(g) / 4, h(g)));
  return P;
}
std::vector<DotMeas> seen(const StereoModel& m, const DotTable& t, const Rigid& T) {
  std::vector<DotMeas> out;
  for (int cam = 0; cam < 2; ++cam)
    for (int i = 0; i < int(t.dots.size()); ++i) {
      cv::Vec2d px;
      if (dot_faces_camera(m, cam, t.dots[size_t(i)], T, 0.3) && predict_dot_pixel(m, cam, t.dots[size_t(i)], T, 8, px))
        out.push_back({cam, i, px[0], px[1]});
    }
  return out;
}
}
TEST(DiscPlane, FitsTheDiscAndLeavesTheObjectOut) {
  const Rigid T = testrig::tt_pose(20);
  const Rigid rough = T * Rigid{rot_exp({0.01, -0.008, 0}), {0, 0, 0}};
  const DiscFit f = fit_disc_plane(disc_and_box(T, 35), rough, kTop);
  ASSERT_TRUE(f.ok) << f.why;
  EXPECT_LT(deg_between(f.plane.n, plane_in_rig(T, kTop).n), 0.02);
  EXPECT_NEAR(f.plane.d, plane_in_rig(T, kTop).d, 0.05);
}
TEST(DiscPlane, RefusesAFlatObjectAboveTheDisc) {
  const Rigid T = testrig::tt_pose(0);
  const DiscFit f = fit_disc_plane(disc_and_box(T, 0, 1.5), T, kTop);
  EXPECT_FALSE(f.ok);
  EXPECT_NE(f.why.find("height"), std::string::npos);
}
TEST(DiscPlane, RefusesANarrowStrip) {
  const Rigid T = testrig::tt_pose(0);
  std::vector<cv::Vec3d> P;
  for (int i = 0; i < 3000; ++i) P.push_back(T * cv::Vec3d(-70 + 140.0 * i / 3000, i % 5, 0));
  EXPECT_FALSE(fit_disc_plane(P, T, kTop).ok);
}
TEST(DiscPlane, DotsGiveTurnAndShiftOnTheMeasuredPlane) {
  const StereoModel m = testrig::stereo();
  const DotTable table = nominal_table(TurntableGeometry{});
  const Rigid truth = testrig::tt_pose(33, {0.004, -0.003, 0}, {1, -0.5, 0.2});
  const Rigid off = truth * Rigid{rot_exp({0.009, -0.007, 0.008}), {0.6, -0.4, 0.5}};
  const Rigid on = onto_plane(off, kTop, plane_in_rig(truth, kTop));
  const PoseSolution s = solve_in_plane(m, table, seen(m, table, truth), on, kTop, SolveParams{});
  ASSERT_TRUE(s.ok);
  EXPECT_LT(cv::norm(rot_log(s.pose.R.t() * truth.R)) * 180 / CV_PI, 0.01);
  EXPECT_LT(cv::norm(s.pose.t - truth.t), 0.02);
}
```

- [ ] **Step 2:** Run `docker/build.sh test`. Expected: compile failure, `turntable/disc_plane.hpp` not found.

- [ ] **Step 3: Implement `disc_plane.cpp`**

```cpp
#include "turntable/disc_plane.hpp"
#include <algorithm>
#include <cmath>
#include <opencv2/core.hpp>
namespace scanner {
Plane plane_in_rig(const Rigid& pose, const Plane& in_disc) {
  const cv::Vec3d n = pose.R * in_disc.n;
  return Plane{n, in_disc.d + n.dot(pose.t), 0, 0};
}

DiscFit fit_disc_plane(const std::vector<cv::Vec3d>& rig_pts, const Rigid& rough, const Plane& in_disc, const DiscFitParams& p) {
  DiscFit f;
  const Rigid inv = rough.inverse();
  std::vector<cv::Vec3d> near;
  for (const cv::Vec3d& X : rig_pts) {
    const cv::Vec3d q = inv * X;
    if (std::hypot(q[0], q[1]) < p.radius_mm && std::abs(signed_distance(in_disc, q)) < p.band_mm) near.push_back(X);
  }
  const auto r = int(near.size()) >= p.min_points ? fit_plane_ransac(near, p.inlier_mm, 200) : std::nullopt;
  f.points = r ? int(r->inliers.size()) : int(near.size());
  if (!r || f.points < p.min_points) { f.why = "too few disc points (" + std::to_string(f.points) + ")"; return f; }
  f.plane = r->plane;
  const Plane want = plane_in_rig(rough, in_disc);
  if (f.plane.n.dot(want.n) < 0) { f.plane.n = -f.plane.n; f.plane.d = -f.plane.d; }
  cv::Vec3d mid(0, 0, 0);
  for (int i : r->inliers) mid += near[size_t(i)];
  mid *= 1.0 / f.points;
  cv::Matx33d C = cv::Matx33d::zeros();
  for (int i : r->inliers) { const cv::Vec3d v = near[size_t(i)] - mid; C += v * v.t(); }
  cv::Vec3d ev;
  cv::eigen(C * (1.0 / f.points), ev);   // largest first: ev[1] is the narrower in-plane direction
  f.spread_mm = std::sqrt(std::max(0.0, ev[1]));
  if (f.spread_mm < p.min_spread_mm) { f.why = "disc points only in a narrow strip"; return f; }
  const double deg = std::acos(std::min(1.0, f.plane.n.dot(want.n))) * 180 / CV_PI;
  if (deg > p.max_deg) { f.why = "the plane is tilted " + std::to_string(deg) + " deg from the dots"; return f; }
  const cv::Vec3d center = rough * (in_disc.n * in_disc.d);
  if (std::abs(signed_distance(f.plane, center)) > p.max_mm) { f.why = "wrong height (a flat object on the disc?)"; return f; }
  f.ok = true;
  return f;
}

Rigid onto_plane(const Rigid& pose, const Plane& in_disc, const Plane& in_rig) {
  const cv::Vec3d now = pose.R * in_disc.n, axis = now.cross(in_rig.n), c = pose * (in_disc.n * in_disc.d);
  const double s = cv::norm(axis);
  const cv::Matx33d Q = s > 1e-12 ? rot_exp(axis * (std::atan2(s, now.dot(in_rig.n)) / s)) : cv::Matx33d::eye();
  Rigid out{Q * pose.R, c + Q * (pose.t - c)};
  out.t += (in_rig.d - in_rig.n.dot(c)) * in_rig.n;
  return out;
}

PoseSolution solve_in_plane(const StereoModel& m, const DotTable& table, const std::vector<DotMeas>& meas, const Rigid& on_plane,
                            const Plane& in_disc, const SolveParams& p) {
  PoseSolution sol;
  const cv::Vec3d n = on_plane.R * in_disc.n;
  const cv::Vec3d e1 = cv::normalize(n.cross(std::abs(n[0]) < 0.9 ? cv::Vec3d(1, 0, 0) : cv::Vec3d(0, 1, 0))), e2 = n.cross(e1);
  auto move = [&](const Rigid& T, const cv::Vec3d& x) {   // x: turn [rad], shift along e1, e2 [mm]
    const cv::Vec3d c = T * (in_disc.n * in_disc.d);
    const cv::Matx33d Q = rot_exp(n * x[0]);
    return Rigid{Q * T.R, c + Q * (T.t - c) + x[1] * e1 + x[2] * e2};
  };
  auto resid = [&](const Rigid& T, const DotMeas& d, cv::Vec2d& r) {
    cv::Vec2d px;
    if (!predict_dot_pixel(m, d.cam, table.dots[size_t(d.idx)], T, p.rim_samples, px)) return false;
    r = px - cv::Vec2d(d.u, d.v);
    return true;
  };
  sol.pose = on_plane;
  sol.kept.assign(meas.size(), 1);
  for (int pass = 0; pass < 2; ++pass) {
    for (int it = 0; it < p.max_iter; ++it) {
      cv::Matx33d A = cv::Matx33d::zeros();
      cv::Vec3d b(0, 0, 0);
      for (size_t i = 0; i < meas.size(); ++i) {
        cv::Vec2d r, rk;
        if (!sol.kept[i] || !resid(sol.pose, meas[i], r)) continue;
        cv::Matx23d J;
        for (int k = 0; k < 3; ++k) {
          cv::Vec3d h(0, 0, 0);
          h[k] = 1e-5;
          if (!resid(move(sol.pose, h), meas[i], rk)) rk = r;
          J(0, k) = (rk[0] - r[0]) / 1e-5; J(1, k) = (rk[1] - r[1]) / 1e-5;
        }
        const double e = cv::norm(r), w = meas[i].wv * (e > p.huber_px ? p.huber_px / e : 1.0);
        A += w * (J.t() * J);
        b += w * (J.t() * r);
      }
      cv::Vec3d x;
      if (!cv::solve(A, -b, x, cv::DECOMP_CHOLESKY)) return PoseSolution{};
      sol.pose = move(sol.pose, x);
      if (cv::norm(x) < 1e-7) break;
    }
    double sum = 0;
    int used = 0;
    sol.n_used[0] = sol.n_used[1] = 0;
    for (size_t i = 0; i < meas.size(); ++i) {
      cv::Vec2d r;
      sol.kept[i] = resid(sol.pose, meas[i], r) && cv::norm(r) <= p.reject_px;
      if (sol.kept[i]) { sum += r.dot(r); ++used; ++sol.n_used[meas[i].cam]; }
    }
    if (used < 4) return PoseSolution{};
    sol.rms_px = std::sqrt(sum / used);
  }
  sol.ok = true;
  return sol;
}
}  // namespace scanner
```

- [ ] **Step 4:** Run `docker/build.sh test`. Expected: all tests pass, including the 4 `DiscPlane` tests.

---

### Task 2: Disc plane calibration (the go/no-go check)

**Files:**
- Create: `src/cli/disc_sweep.hpp`, `src/cli/disc_sweep.cpp` (the probe sweep, shared by the scan and the calibration)
- Modify: `src/turntable/calib_data.hpp`, `src/calib/calib_file.cpp:68-162`, `src/cli/cmd_scan_pose.cpp:343-406`, `src/cli/cmd_turntable_calib.cpp`, `src/common/config.hpp:30`, `src/common/config.cpp:126-135`, `config/scanner.json`, `tests/cli/cli_sources.cpp`
- Test: `tests/calib/test_calib_file.cpp`, `tests/turntable/test_disc_plane.cpp`

**Interfaces — produces:**

```cpp
// calib_data.hpp, in TurntableCalib
std::optional<Plane> disc_plane;   // the disc top in the disc frame, as the laser sees it; absent: not calibrated
// config.hpp, in IoConfig
double servo_probe_gain = 16;
// disc_plane.hpp: one station's plane seen from the axis frame, turned back by the disc's angle
Plane plane_at_zero(const Rigid& axis_from_rig, const Plane& in_rig, double theta_deg);
struct PlaneMean { Plane plane; double spread_deg = 0, spread_mm = 0; };
PlaneMean mean_plane(const std::vector<Plane>& p);   // spread: the largest distance from the mean (angle, d)
// disc_sweep.hpp
struct ProbeResult { std::vector<cv::Vec3d> rig_pts; std::vector<double> seen; };   // seen: servo angles that showed an object
// One pass over the full sweep at servo_probe_exposure_us and servo_probe_gain; the laser stays on afterwards.
ProbeResult probe_sweep(const Config& cfg, const CalibFile& calib, CaptureController& ctl, Servo& servo, const std::optional<Rigid>& pose);
```

`plane_at_zero` in words: `n_a = axis_from_rig.R * n`, `d_a = d + n_a.dot(axis_from_rig.t)`, then turn `n_a` by `-theta_deg` about z; `d` stays. It does not use the tilt of the dot pose, only its turn.

- [ ] **Step 1: Failing tests**

```cpp
TEST(DiscPlane, SamePlaneInTheDiscFrameAtEveryTurn) {
  const Rigid axis = testrig::tt_pose(0);   // rig <- axis
  const Plane truth{cv::normalize(cv::Vec3d(0.004, -0.002, 1)), 0.3, 0, 0};
  std::vector<Plane> got;
  for (int k = 0; k < 8; ++k) {
    const Rigid T = axis * Rigid{rot_exp({0, 0, k * CV_PI / 4}), {0, 0, 0}};
    got.push_back(plane_at_zero(axis.inverse(), plane_in_rig(T, truth), k * 45.0));
  }
  const PlaneMean m = mean_plane(got);
  EXPECT_LT(deg_between(m.plane.n, truth.n), 1e-4);
  EXPECT_NEAR(m.plane.d, truth.d, 1e-6);
  EXPECT_LT(m.spread_deg, 1e-3);
}
```

In `tests/calib/test_calib_file.cpp` add a round trip: save a `CalibFile` whose turntable has `disc_plane = Plane{{0.01, 0, 0.99995}, 0.2, 0, 0}`, load it, expect the same `n` and `d`; and load a file without the key, expect `!disc_plane`.

- [ ] **Step 2:** `docker/build.sh test`. Expected: compile failure (`plane_at_zero`, `disc_plane` unknown).

- [ ] **Step 3: Implement.**
  - `calib_file.cpp`: write `"disc_plane": {"n": [x, y, z], "d": mm}` inside `turntable` only when set; read it when present.
  - `config.cpp`: `r.get("servo_probe_gain", x.servo_probe_gain);`, require `> 0`; add `"servo_probe_gain": 16.0` to `config/scanner.json`.
  - `disc_sweep.cpp`: move the loop at `cmd_scan_pose.cpp:385-399` into `probe_sweep`. Differences from today: `ctl.use_gain(cfg.io.servo_probe_gain)` before the stream and `ctl.use_gain(cfg.capture.gain)` after it; every point of `build_profile` is kept in `rig_pts` (no crop); `seen` uses the pose only for the height test (`(pose->inverse() * X)[2] > 2`); the laser search area is `make_disc_roi` with the rim placed by `*pose` when there is one, so a tilted disc stays inside.
  - `cmd_scan_pose.cpp`: call `probe_sweep`; use the same pose-following rim for the scan ROI (line 314: `(pose ? *pose : calib.turntable->rig_from_axis) * ...`).
  - `cmd_turntable_calib.cpp`: after the calibration is saved, with a motor board and a servo: for `k = 0..7`, `measure_pose` (acquire with `expect_deg` = `-k * 45`), `probe_sweep`, `fit_disc_plane(..., expected = z=0 plane)`, `plane_at_zero`, then turn 45 deg. Print per position `disc plane: k/8: N points, spread S mm` or `why`. With at least 6 good positions store `mean_plane`, save, and print `disc plane: repeats to X deg, Y mm over N positions`. Otherwise print `disc plane: NOT calibrated: <why>`. The dot calibration stays saved either way.
  - For this first calibration, use `max_deg = 3` and `max_mm = 3` (the real disc top is not yet known).

- [ ] **Step 4:** `docker/build.sh test`, then `docker/build.sh update`. Expected: tests pass, `dist/scanner-0.2.98.update` is built (bump `CMakeLists.txt:2` to 0.2.98 first).

- [ ] **Step 5: STOP. Gate.** The user installs it, runs the turntable calibration on the empty disc, and sends the `disc plane:` lines.
  - Continue if the plane repeats to **0.05 deg** or better with at least 1,000 points per position.
  - If it does not, stop and discuss (surface, sweep range, exposure, gain). Tasks 3 and 4 are not started.

---

### Task 3: Every station measured, starting from the motor angle

**Files:**
- Modify: `src/cli/pose_scan.hpp`, `src/cli/cmd_pose.cpp:23-122`, `src/turntable/pose_measure.hpp/.cpp`, `src/cli/cmd_scan.cpp:65-113`
- Test: `tests/turntable/test_pose_measure.cpp`

**Interfaces — produces:**

```cpp
// pose_measure.hpp, in PoseCollector: the kept dot measurements of every frame in the window
std::vector<DotMeas> measurements() const;
// pose_scan.hpp: start = where the motor put the disc (rig <- disc); the dots are looked for there, with no whole-image search
int measure_pose(const Config&, const CalibFile&, CaptureController&, const std::filesystem::path& out_json, bool hold,
                 const DotLogTo* log = nullptr, std::optional<double> expect_deg = std::nullopt,
                 const Rigid* start = nullptr, std::vector<DotMeas>* dots = nullptr);
```

- [ ] **Step 1: Failing test**

```cpp
TEST(PoseCollector, KeepsTheDotsOfItsWindow) {
  PoseCollector col(PoseMeasureParams{2, 0.1, 0.2, 0}, Rigid{});
  PoseEstimate e;
  e.valid = true;
  e.kept = {{0, 3, 1, 2}};
  for (int i = 0; i < 3; ++i) col.add(e);
  ASSERT_EQ(col.measurements().size(), 2u);   // only the window
  EXPECT_EQ(col.measurements()[0].idx, 3);
}
```

- [ ] **Step 2:** `docker/build.sh test`. Expected: compile failure, `measurements` is not a member.

- [ ] **Step 3: Implement.**

```cpp
std::vector<DotMeas> measurements() const {
  std::vector<DotMeas> out;
  for (const PoseEstimate& e : win_) out.insert(out.end(), e.kept.begin(), e.kept.end());
  return out;
}
```

In `measure_pose`:

```cpp
const bool acquiring = !tt.locked() && !start;
const Rigid predicted = tt.locked() || !start ? tt.predict(p.f0.ts_ns) : *start;
// ... unchanged: observe, update, collect
if (dots) *dots = col.measurements();   // after the loop, when done
```

In `cmd_scan.cpp`, `s.pose`: station 1 of the level turn and of each tilted turn stays as today (search with `expect_deg`). Every other station, instead of `write_pose_file`:

```cpp
const Rigid axis = k >= stations ? turn_axis : axis_from_rig;
start_pose = turned_pose(axis, *last, -step);   // last: the pose the previous station was scanned with
return measure_pose(cfg, calib, ctl, pose_file, false, &log, std::nullopt, &start_pose, &dots);
```

`last` is read from `pose_file` after each station's scan (Task 4 may have corrected it). `log` uses run number `k + 1` and appends. The same `dots` vector is filled for station 1 of every turn.

- [ ] **Step 4:** `docker/build.sh test`. Expected: all tests pass.

---

### Task 4: Tilt and height from the laser at every station

**Files:**
- Modify: `src/cli/pose_scan.hpp`, `src/cli/cmd_scan_pose.cpp`, `src/cli/cmd_scan.cpp:114-132`
- Test: `tests/turntable/test_disc_plane.cpp`

**Interfaces — produces:**

```cpp
// pose_scan.hpp, in ScanArgs
std::vector<DotMeas> dots;          // of this station's pose; empty: the pose is used as it is
std::optional<Plane> fallback;      // rig frame: the plane to use when this station's disc cannot be seen
// disc_plane.hpp
struct RefinedPose { Rigid pose; bool from_laser = false; std::string note; };
RefinedPose refine_pose(const StereoModel& m, const DotTable& table, const std::vector<DotMeas>& dots, const Rigid& dot_pose,
                        const Plane& in_disc, const std::vector<cv::Vec3d>& rig_pts, const std::optional<Plane>& fallback,
                        const SolveParams& p, const DiscFitParams& fit = {});
```

- [ ] **Step 1: Failing test**

```cpp
TEST(DiscPlane, ReportsAStationWhoseDiscIsNotSeen) {
  const StereoModel m = testrig::stereo();
  const DotTable table = nominal_table(TurntableGeometry{});
  const Rigid T = testrig::tt_pose(10);
  const auto dots = seen(m, table, T);
  const RefinedPose blind = refine_pose(m, table, dots, T, kTop, {}, std::nullopt, SolveParams{});
  EXPECT_FALSE(blind.from_laser);
  EXPECT_NE(blind.note.find("too few"), std::string::npos);
  EXPECT_LT(cv::norm(blind.pose.t - T.t), 1e-9);   // the dot pose stays
  const RefinedPose good = refine_pose(m, table, dots, T, kTop, disc_and_box(T, 35), std::nullopt, SolveParams{});
  EXPECT_TRUE(good.from_laser) << good.note;
}
```

- [ ] **Step 2:** `docker/build.sh test`. Expected: compile failure, `refine_pose` unknown.

- [ ] **Step 3: Implement.**

```cpp
RefinedPose refine_pose(const StereoModel& m, const DotTable& table, const std::vector<DotMeas>& dots, const Rigid& dot_pose,
                        const Plane& in_disc, const std::vector<cv::Vec3d>& rig_pts, const std::optional<Plane>& fallback,
                        const SolveParams& p, const DiscFitParams& fit) {
  RefinedPose out{dot_pose, false, ""};
  const DiscFit f = fit_disc_plane(rig_pts, dot_pose, in_disc, fit);
  if (!f.ok && !fallback) { out.note = f.why + ": tilt from the dots"; return out; }
  const Plane use = f.ok ? f.plane : *fallback;
  const PoseSolution s = solve_in_plane(m, table, dots, onto_plane(dot_pose, in_disc, use), in_disc, p);
  if (!s.ok) { out.note = "the dots do not fit the disc plane: tilt from the dots"; return out; }
  out.pose = s.pose;
  out.from_laser = f.ok;
  if (!f.ok) out.note = f.why + ": tilt from the motor position";
  return out;
}
```

In `scan_pose`, after `probe_sweep` and before the scan stream, when `disc_plane` is calibrated and `a.dots` is not empty:

```cpp
const RefinedPose r = refine_pose(calib.model, calib.turntable->table, a.dots, *fixed, *calib.turntable->disc_plane,
                                  probe.rig_pts, a.fallback, track_params_from(cfg.turntable).solve);
if (!r.note.empty()) std::printf("scan: WARNING disc plane: %s\n", r.note.c_str());
fixed = r.pose;
fixed_axis = axis_pose(calib.turntable->rig_from_axis.inverse(), *fixed);
write_pose_file(a.pose_file, calib.turntable->rig_from_axis.inverse(), *fixed);
```

`inv` must be computed after this block. Without a calibrated plane or without a probe, print once why the dot pose is used.

In `cmd_scan.cpp`, `s.scan`: `a.dots = dots;` and, for every station after the first of its turn, `a.fallback = plane_in_rig(start_pose, *calib.turntable->disc_plane)` when the plane is calibrated.

- [ ] **Step 4:** `docker/build.sh test`. Expected: all tests pass.

---

### Task 5: Page defaults and documentation

**Files:**
- Modify: `web/index.html:79-80`, `web/README.md`

- [ ] **Step 1:** Change the two checkboxes to:

```html
<label class="row gap6" title="Use the pose measured at each station (dots and disc plane). Off: the motor angle alone."><input id="useDots" type="checkbox" checked> Dots</label>
<label class="row gap6" title="Fit the stations to each other by the shape of the object. Off by default: the measured poses are used."><input id="useIcp" type="checkbox"> ICP</label>
```

With Dots on and ICP off `align()` moves no point, so the processed view is the disc cut and the outlier filter (`web/filter.js`) only.

- [ ] **Step 2:** In `web/README.md`, describe the station order (dots, probe with disc plane, scan) and the new defaults.

- [ ] **Step 3:** Run `for f in cloud mesh scanfile align merge filter live; do node tests/web/${f}_check.mjs; done`. Expected: every check passes.

- [ ] **Step 4:** `docker/build.sh test && docker/build.sh update`. Expected: all tests pass, update file built (version 0.2.99).

---

## Verification on the scanner (user)

1. Turntable calibration on the empty disc: `disc plane: repeats to ...` (the gate in Task 2).
2. Level scan of the box: no `WARNING disc plane` lines; compare the Raw view with an earlier scan.
3. Tilted scan: the tilted turn must line up with the level turn with ICP off.
