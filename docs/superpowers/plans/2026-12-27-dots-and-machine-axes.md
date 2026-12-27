# Robust Dot Poses With Calibrated Turn and Tilt Axes — Implementation Plan

> **Changed during implementation (2026-12-28), at the user's request:** every station's pose is the **full six-value** dot fit, so lean and shift in any direction are covered. The calibrated axes only say where to look (first station of a tilted turn) and warn when the disc is not where they put it (`machine_check` replaces `station_pose`; Tasks 3 and 5 are changed accordingly). All tasks ship in one update, 0.2.98; the two gates are checks on the scanner after installing.

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans (or superpowers:subagent-driven-development) to implement this plan task by task. Steps use checkbox (`- [ ]`) syntax.

**Goal:** At the start of every station the dots give the turn and the tilt angle, reliably enough to keep the total scan error below 0.05 mm.

**Architecture:** Calibration learns the machine once: the turn axis, the tilt axis and how the disc sits on the turn axis. At a station only two numbers are then unknown (turn θ, tilt arm angle α) instead of six. A free 6-unknown solve of the same dots runs beside it as a check.

**Tech Stack:** C++20, OpenCV, GoogleTest (`docker/build.sh test`), plain JS web page.

**Spec:** this conversation (2026-12-27). Requirements are copied below.

## Global Constraints

- Paths are relative to `firmware/scanner`.
- No hardware changes. No laser disc plane (on hold, see `2026-12-27-dots-and-disc-plane.md`).
- Dots are detected at the start of every station, laser off, starting from the motor position.
- ICP is off by default; its code and checkbox stay. The processed view on the PC only removes outliers.
- A station that does not fit is reported, never silently guessed.
- No new buttons: **Turntable calibration** runs all calibration steps.
- No commits and no install on the Pi unless the user asks. United States English.

## Assumption to confirm

The turntable, with its motor, sits on the tilt arm, so a tilt moves the turn axis as one rigid body.

## Review Focus

1. Dots visible on one side only when tilted: the 2-unknown solve still works, and `pose_min_arc_deg` still applies.
2. Something moved since calibration (scanner bumped, disc re-seated): the 6-unknown check disagrees and the scan says so.
3. Old `calib.json` without axis data: the scan behaves as today and asks for a turntable calibration.
4. Arm not level when the turntable calibration starts: every later angle is off, so it must say to press Home first.
5. No motor board (hand-turned calibration): the turn part works, the tilt part is skipped with a message.

---

### Task 1: Measure the noise (gate)

**Files:** Modify `src/turntable/pose_measure.hpp/.cpp`, `src/cli/cmd_turntable_calib.cpp`. Test `tests/turntable/test_pose_measure.cpp`.

**Produces:**

```cpp
// How much repeated measurements of one unmoved pose differ: standard deviations.
struct PoseNoise { int n = 0; double turn_deg = 0, tilt_deg = 0, shift_mm = 0; };
PoseNoise pose_noise(const Rigid& axis_from_rig, const std::vector<Rigid>& poses);
```

- [ ] **Step 1: Failing test**

```cpp
TEST(PoseNoise, IsTheSpreadOfRepeatedMeasurements) {
  const Rigid a{rot_exp({0, 0, 0.001}), {0.01, 0, 0}}, b{rot_exp({0, 0, -0.001}), {-0.01, 0, 0}};
  const PoseNoise n = pose_noise(Rigid{}, {a, b, a, b});
  EXPECT_EQ(n.n, 4);
  EXPECT_NEAR(n.turn_deg, 0.001 * 180 / CV_PI, 1e-4);
  EXPECT_NEAR(n.shift_mm, 0.01, 1e-6);
}
```

- [ ] **Step 2:** `docker/build.sh test`: compile failure, `pose_noise` unknown.
- [ ] **Step 3:** Implement: for each pose `AxisPose a = axis_pose(axis_from_rig, p)`; standard deviation (about the mean) of `theta_deg` (differences wrapped with `std::remainder(.., 360)`), of the tilt vector (`hypot` of the two deviations) and of the 3D shift. In `run_turntable_calib`, after `save_calib`, call `measure_pose` 20 times with the disc still and print `noise: 20 measurements: turn X deg, tilt Y deg, position Z mm`.
- [ ] **Step 4:** `docker/build.sh test` passes; `docker/build.sh update` (version 0.2.98).
- [ ] **Step 5: GATE.** The user runs the turntable calibration and sends the `noise:` line. At 90 mm from the axis, 0.03 deg is 0.05 mm. Continue if turn and tilt are at most 0.02 deg and position at most 0.02 mm. Otherwise stop and look at exposure, focus and camera calibration first.

---

### Task 2: Better turn calibration

**Files:** Create `src/turntable/machine.hpp/.cpp`. Modify `src/turntable/calib_data.hpp`, `src/calib/calib_file.cpp`, `src/turntable/turntable_calib.cpp`. Test `tests/turntable/test_machine.cpp`, `tests/turntable/test_calibrate.cpp`, `tests/calib/test_calib_file.cpp`.

**Produces:**

```cpp
// machine.hpp
struct TiltAxis { cv::Vec3d p{0, 0, 0}, u{1, 0, 0}; double scale = 1, residual_mm = 0; };   // line in the rig frame; scale: turned / commanded
// calib_data.hpp, in TurntableCalib
std::optional<Rigid> disc_on_axis;   // how the disc sits on the turn axis (axis frame, turn 0)
std::optional<TiltAxis> tilt_axis;
// machine.hpp
Rigid disc_on_axis(const Rigid& axis_from_rig, const std::vector<Rigid>& poses);
```

- [ ] **Step 1: Failing test**

```cpp
TEST(Machine, FindsHowTheDiscSitsOnTheAxis) {
  const Rigid axis = testrig::tt_pose(0), M{rot_exp({0.003, -0.002, 0}), {0.8, -0.3, 0.1}};
  std::vector<Rigid> poses;
  for (int k = 0; k < 36; ++k) poses.push_back(axis * Rigid{rot_exp({0, 0, k * CV_PI / 18}), {0, 0, 0}} * M);
  const Rigid got = disc_on_axis(axis.inverse(), poses);
  EXPECT_LT(cv::norm(got.t - M.t), 1e-6);
  EXPECT_LT(cv::norm(rot_log(got.R.t() * M.R)), 1e-6);
}
```

- [ ] **Step 2:** `docker/build.sh test`: fails to compile.
- [ ] **Step 3:** Implement: `AxisPose a = axis_pose(axis_from_rig, T)`, `M_k = Rz(-a.theta_deg) * axis_from_rig * T`, return `median_pose(M)`. `TurntableCalibrator::finish` sets `disc_on_axis` from its refined poses. Store both new fields in `calib.json` (round-trip test as for the other fields; files without them load). A new turn calibration drops `tilt_axis`.
- [ ] **Step 4:** Add to the calibration report the largest distance between a frame's pose and the model `rig_from_axis * Rz(θ) * disc_on_axis` (deg and mm): this is the turntable's mechanical play. Tests pass.

---

### Task 3: Solve a station for turn and tilt only

**Files:** `src/turntable/machine.hpp/.cpp`, `tests/turntable/test_machine.cpp`.

**Produces:**

```cpp
struct Machine { Rigid rig_from_axis, disc_on_axis; std::optional<TiltAxis> tilt; };
Rigid machine_pose(const Machine& m, double theta_deg, double alpha_deg);
struct MachineSolution { bool ok = false; double theta_deg = 0, alpha_deg = 0, rms_px = 0; Rigid pose; };
// Starts at theta0/alpha0 (the motors). Without a tilt axis alpha stays 0.
MachineSolution solve_machine(const StereoModel&, const DotTable&, const std::vector<DotMeas>&, const Machine&,
                              double theta0_deg, double alpha0_deg, const SolveParams&);
```

- [ ] **Step 1: Failing test**

```cpp
TEST(Machine, DotsGiveTurnAndTilt) {
  const StereoModel s = testrig::stereo();
  const DotTable table = nominal_table(TurntableGeometry{});
  const Machine m{testrig::tt_pose(0), Rigid{rot_exp({0.003, 0, 0}), {0.5, 0, 0}},
                  TiltAxis{{0, 40, 250}, {1, 0, 0}, 1, 0}};
  const Rigid truth = machine_pose(m, 31.2, 9.6);
  std::vector<DotMeas> meas;
  for (int cam = 0; cam < 2; ++cam)
    for (int i = 0; i < int(table.dots.size()); ++i) {
      cv::Vec2d px;
      if (dot_faces_camera(s, cam, table.dots[size_t(i)], truth, 0.3) && predict_dot_pixel(s, cam, table.dots[size_t(i)], truth, 8, px))
        meas.push_back({cam, i, px[0], px[1]});
    }
  const MachineSolution got = solve_machine(s, table, meas, m, 30, 10, SolveParams{});
  ASSERT_TRUE(got.ok);
  EXPECT_NEAR(got.theta_deg, 31.2, 0.001);
  EXPECT_NEAR(got.alpha_deg, 9.6, 0.001);
}
```

- [ ] **Step 2:** `docker/build.sh test`: fails to compile.
- [ ] **Step 3: Implement**

```cpp
Rigid machine_pose(const Machine& m, double theta_deg, double alpha_deg) {
  const Rigid turned = m.rig_from_axis * Rigid{rot_exp({0, 0, theta_deg * CV_PI / 180}), {0, 0, 0}} * m.disc_on_axis;
  if (!m.tilt) return turned;
  const cv::Matx33d R = rot_exp(m.tilt->u * (alpha_deg * CV_PI / 180));
  return Rigid{R, m.tilt->p - R * m.tilt->p} * turned;
}
MachineSolution solve_machine(const StereoModel& s, const DotTable& table, const std::vector<DotMeas>& meas, const Machine& m,
                              double theta0, double alpha0, const SolveParams& p) {
  cv::Vec2d x(theta0, m.tilt ? alpha0 : 0.0);
  std::vector<char> use(meas.size(), 1);
  auto residual = [&](const cv::Vec2d& at, const DotMeas& d, cv::Vec2d& r) {
    cv::Vec2d px;
    if (!predict_dot_pixel(s, d.cam, table.dots[size_t(d.idx)], machine_pose(m, at[0], at[1]), p.rim_samples, px)) return false;
    r = px - cv::Vec2d(d.u, d.v);
    return true;
  };
  MachineSolution out;
  for (int pass = 0; pass < 2; ++pass) {
    for (int it = 0; it < p.max_iter; ++it) {
      cv::Matx22d A = cv::Matx22d::zeros();
      cv::Vec2d b(0, 0);
      for (size_t i = 0; i < meas.size(); ++i) {
        cv::Vec2d r, moved;
        if (!use[i] || !residual(x, meas[i], r)) continue;
        cv::Matx22d J = cv::Matx22d::zeros();
        for (int k = 0; k < (m.tilt ? 2 : 1); ++k) {
          cv::Vec2d at = x;
          at[k] += 1e-3;
          if (!residual(at, meas[i], moved)) moved = r;
          J(0, k) = (moved[0] - r[0]) / 1e-3; J(1, k) = (moved[1] - r[1]) / 1e-3;
        }
        const double e = cv::norm(r), w = meas[i].wv * (e > p.huber_px ? p.huber_px / e : 1.0);
        A += w * (J.t() * J);
        b += w * (J.t() * r);
      }
      if (!m.tilt) A(1, 1) = 1;
      cv::Vec2d dx;
      if (!cv::solve(A, -b, dx, cv::DECOMP_CHOLESKY)) return out;
      x += dx;
      if (cv::norm(dx) < 1e-6) break;
    }
    double sum = 0;
    int used = 0;
    for (size_t i = 0; i < meas.size(); ++i) {
      cv::Vec2d r;
      use[i] = residual(x, meas[i], r) && cv::norm(r) <= p.reject_px;
      if (use[i]) { sum += r.dot(r); ++used; }
    }
    if (used < 6) return out;
    out.rms_px = std::sqrt(sum / used);
  }
  out.ok = true;
  out.theta_deg = x[0]; out.alpha_deg = x[1];
  out.pose = machine_pose(m, x[0], x[1]);
  return out;
}
```

- [ ] **Step 4:** Tests pass.

---

### Task 4: Tilt calibration (gate)

**Files:** `src/turntable/machine.hpp/.cpp`, `src/cli/cmd_turntable_calib.cpp`, `tests/turntable/test_machine.cpp`.

**Produces:**

```cpp
struct TiltSample { double commanded_deg; Rigid level, tilted; };   // two poses at the same turn
std::optional<TiltAxis> fit_tilt_axis(const std::vector<TiltSample>& s);   // nullopt: fewer than 3 samples of 2 deg or more
```

- [ ] **Step 1: Failing test**

```cpp
TEST(Machine, FindsTheTiltAxis) {
  Machine m{testrig::tt_pose(0), Rigid{}, TiltAxis{{0, 40, 250}, cv::normalize(cv::Vec3d(1, 0.02, 0)), 1, 0}};
  std::vector<TiltSample> s;
  for (double a : {-16.0, -8.0, 8.0, 16.0}) s.push_back({a, machine_pose(m, 0, 0), machine_pose(m, 0, a * 0.97)});
  const auto t = fit_tilt_axis(s);
  ASSERT_TRUE(t.has_value());
  EXPECT_LT(cv::norm(t->u - m.tilt->u), 1e-6);
  EXPECT_LT(cv::norm((m.tilt->p - t->p).cross(m.tilt->u)), 1e-4);   // the same line
  EXPECT_NEAR(t->scale, 0.97, 1e-6);
  EXPECT_LT(t->residual_mm, 1e-4);
}
```

- [ ] **Step 2:** `docker/build.sh test`: fails to compile.
- [ ] **Step 3: Implement**

```cpp
std::optional<TiltAxis> fit_tilt_axis(const std::vector<TiltSample>& s) {
  std::vector<Rigid> D;
  std::vector<double> cmd;
  cv::Vec3d sum(0, 0, 0);
  for (const TiltSample& k : s) {
    if (std::abs(k.commanded_deg) < 2) continue;
    D.push_back(k.tilted * k.level.inverse());
    cmd.push_back(k.commanded_deg);
    sum += rot_log(D.back().R) * (k.commanded_deg > 0 ? 1.0 : -1.0);
  }
  if (D.size() < 3 || cv::norm(sum) < 1e-6) return std::nullopt;
  TiltAxis t;
  t.u = cv::normalize(sum);
  const int n = int(D.size());
  cv::Mat A(3 * n + 1, 3, CV_64F), b(3 * n + 1, 1, CV_64F);
  double scale = 0;
  std::vector<cv::Matx33d> R(D.size());
  for (int i = 0; i < n; ++i) {
    const double alpha = t.u.dot(rot_log(D[size_t(i)].R));
    scale += alpha * 180 / CV_PI / cmd[size_t(i)];
    R[size_t(i)] = rot_exp(t.u * alpha);
    const cv::Matx33d E = cv::Matx33d::eye() - R[size_t(i)];
    for (int r = 0; r < 3; ++r) {
      for (int c = 0; c < 3; ++c) A.at<double>(3 * i + r, c) = E(r, c);
      b.at<double>(3 * i + r) = D[size_t(i)].t[r];
    }
  }
  for (int c = 0; c < 3; ++c) A.at<double>(3 * n, c) = t.u[c];   // the point of the line nearest to the rig origin
  b.at<double>(3 * n) = 0;
  cv::Mat p;
  cv::solve(A, b, p, cv::DECOMP_SVD);
  t.p = cv::Vec3d(p.at<double>(0), p.at<double>(1), p.at<double>(2));
  t.scale = scale / n;
  for (int i = 0; i < n; ++i)
    t.residual_mm = std::max(t.residual_mm, cv::norm(D[size_t(i)].t - (cv::Matx33d::eye() - R[size_t(i)]) * t.p));
  return t;
}
```

`residual_mm` from the fit is taken at the rig origin, far from the disc. The calibration (step 4) therefore replaces it with the error at the dots: for every sample, the largest distance between a table dot placed by the measured pose and by the fitted axis turned by that sample's own angle (`D` against `rot_exp(u * α)` about `p`, applied to `level * dot`).

- [ ] **Step 4:** In `run_turntable_calib`, with a motor board: refuse to start if the tilt count is not 0 ("press Home first"). After the turn part and the noise test, at turn 0 and at turn 90 deg: measure level, then for `α` in -A, -A/2, A/2, A (`A` = the largest of 16 and |`scan_tilts_deg`|) `tilt_to(board, cfg, α)` and measure. Return level, fit, save, print `tilt axis: N positions, turned/commanded X, largest dot error Y mm`.
- [ ] **Step 5:** Tests pass; update file (0.2.99).
- [ ] **Step 6: GATE.** The user runs the calibration. Continue if the largest dot error is at most 0.1 mm. Otherwise the arm does not move as one rigid axis: stop and discuss.

---

### Task 5: Every station from the dots

**Files:** `src/cli/pose_scan.hpp`, `src/cli/cmd_pose.cpp`, `src/turntable/pose_measure.hpp/.cpp`, `src/cli/cmd_scan.cpp`, `tests/turntable/test_pose_measure.cpp`, `tests/turntable/test_machine.cpp`.

**Produces:**

```cpp
std::vector<DotMeas> PoseCollector::measurements() const;   // kept dots of every frame in the window
// start: where the motors put the disc; dots are searched there. dots: receives measurements().
int measure_pose(..., std::optional<double> expect_deg = std::nullopt, const Rigid* start = nullptr, std::vector<DotMeas>* dots = nullptr);
struct StationPose { bool ok = false; Rigid pose; double theta_deg = 0, alpha_deg = 0; std::string warning; };
StationPose station_pose(const StereoModel&, const DotTable&, const std::vector<DotMeas>&, const Machine&,
                         double theta0_deg, double alpha0_deg, const Rigid& free_pose, const SolveParams&);
```

`station_pose` rules: solve with `solve_machine`. Not ok, or `rms_px > 1.0`: `ok = false` with the reason, and the scan stops at that station. If the free 6-unknown pose differs by more than 0.3 deg or 0.3 mm: keep the machine pose and set a warning that says by how much and to recalibrate if it repeats.

- [ ] **Step 1: Failing tests** for `measurements()` (two frames of the window, one dot each) and for `station_pose` (exact dots: no warning; `free_pose` shifted by 1 mm: warning; dots of a pose shifted 5 mm sideways: `ok == false`).
- [ ] **Step 2:** `docker/build.sh test`: fails.
- [ ] **Step 3:** Implement. In `measure_pose` with `start`: `acquiring = !tt.locked() && !start` and `predicted = (tt.locked() || !start) ? tt.predict(ts) : *start`.
- [ ] **Step 4:** In `cmd_scan.cpp`, when `disc_on_axis` is calibrated (and, for tilt turns, `tilt_axis`):
  - Station 1: home search as today, then `station_pose`.
  - Station k: `start = machine_pose(m, theta_prev - step, alpha_prev)`, then `measure_pose` with `start`, then `station_pose`.
  - Tilted turn, first station: `start = machine_pose(m, theta_home, angle * tilt.scale)`. No whole-image search.
  - The result is written with `write_pose_file`; `scan_pose` stays unchanged.
  - Print per station: `station k/N: turn X deg, tilt Y deg, dot error Z px`.
  - Without the calibration data: today's behavior and one line asking for a turntable calibration.
- [ ] **Step 5:** Tests pass.

---

### Task 6: ICP off, processed view removes outliers only

**Files:** `web/index.html:79-80`, `web/README.md`, `CMakeLists.txt:2`.

- [ ] **Step 1:**

```html
<label class="row gap6" title="Use the pose measured from the dots at each station. Off: the motor angle alone."><input id="useDots" type="checkbox" checked> Dots</label>
<label class="row gap6" title="Fit the stations to each other by the shape of the object. Off by default: the measured poses are used."><input id="useIcp" type="checkbox"> ICP</label>
```

With Dots on and ICP off, `align()` moves no point, so the processed view is only the disc cut and the outlier filter.

- [ ] **Step 2:** README: the calibration steps and the station order. Version 0.2.100.
- [ ] **Step 3:** `for f in cloud mesh scanfile align merge filter live; do node tests/web/${f}_check.mjs; done`, then `docker/build.sh test && docker/build.sh update`.

---

## Verification (user)

1. Turntable calibration: `noise:` and `tilt axis:` lines within the gates.
2. Level and tilted scan of the box with ICP off: no warnings, and the turns line up.
3. **Sphere check:** scan a matte sphere of measured diameter, placed off center, with tilt turns. Send the saved scan; the sphere centers and radius fitted per station must agree within 0.05 mm. This is the only step that shows absolute errors such as camera calibration.
