#include <gtest/gtest.h>
#include <cmath>
#include <fstream>
#include <unistd.h>
#include <nlohmann/json.hpp>
#include "../calib/calib_test_rig.hpp"
#include "../support/synthetic_rig.hpp"
#include "calib/calib_file.hpp"
#include "calib/synthetic.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "cli/hw_lock.hpp"
#include "common/errors.hpp"
#include "geometry/ply.hpp"
#include "storage/session.hpp"
namespace fs = std::filesystem;
using namespace scanner;

namespace {
constexpr uint16_t kBackground = 40;

struct TmpDir {
  fs::path p;
  explicit TmpDir(const std::string& name)
      : p(fs::temp_directory_path() / ("scanner_cli_" + std::to_string(getpid()) + "_" + name)) {
    fs::remove_all(p);
    fs::create_directories(p);
  }
  ~TmpDir() { std::error_code ec; fs::remove_all(p, ec); }
};

Config offline_config(const fs::path& root) {
  Config cfg;
  cfg.capture.sessions_dir = (root / "sessions").string();
  cfg.capture.calib_dir = (root / "calib").string();
  cfg.capture.min_free_gb = 0;
  cfg.profile.line_axis = LineAxis::Rows;   // synthetic rig: unrotated cameras, vertical laser line
  cfg.peaks.method = PeakMethod::Gauss3;    // exact for the rendered Gaussian line
  return cfg;
}

// Laser-on image: background + a Gaussian line (sigma 1.2 px, height 500) across each image row at the projected
// x of the rig point on that row. Laser-off image = background.
Image16 render_line(const test::SyntheticRig& rig, int cam, const std::vector<cv::Vec3d>& pts) {
  Image16 img(1456, 1088, kBackground);
  for (const auto& X : pts) {
    const cv::Point2d q = cam == 0 ? project_cam0(rig.model, X) : project_cam1(rig.model, X);
    const long row = std::lround(q.y);
    if (row < 0 || row >= img.height) continue;
    for (int x = int(q.x) - 8; x <= int(q.x) + 8; ++x) {
      if (x < 0 || x >= img.width) continue;
      const double v = 500.0 * std::exp(-(x - q.x) * (x - q.x) / (2 * 1.2 * 1.2));
      img.at(x, int(row)) = uint16_t(std::min(1023.0, img.at(x, int(row)) + std::round(v)));
    }
  }
  return img;
}

StereoPair pair_of(Image16 a, Image16 b) {
  StereoPair p;
  p.f0.cam = 0; p.f0.img = std::move(a); p.f0.ts_ns = 1000;
  p.f1.cam = 1; p.f1.img = std::move(b); p.f1.ts_ns = 1010;
  return p;
}

// Session with one stop (step 0) of two laser-on/off index pairs of the synthetic rig.
fs::path make_laser_session(const Config& cfg, const test::SyntheticRig& rig) {
  Session s = Session::create(cfg.capture.sessions_dir, "laser", cfg, "test");
  const auto pts = test::plane_points(rig, 1000, 80);
  const Image16 on0 = render_line(rig, 0, pts), on1 = render_line(rig, 1, pts);
  const Image16 off(1456, 1088, kBackground);
  for (int i = 0; i < 2; ++i) {
    s.save_pair(pair_of(on0, on1), {FrameType::LaserOn, 0, i, 2000, 1, 10});
    s.save_pair(pair_of(off, off), {FrameType::LaserOff, 0, i, 2000, 1, 10});
    s.save_pair(pair_of(off, off), {FrameType::Marker, 0, i, 2000, 1, 10});
  }
  return s.dir();
}

void write_rig_calib(const Config& cfg, const test::SyntheticRig& rig, bool with_plane) {
  CalibFile c;
  c.created = "test";
  c.model = rig.model;
  c.board = cfg.board;
  if (with_plane) {
    Plane p = rig.plane;
    p.rms_mm = 0.05;   // reject threshold 3 x 0.05 mm: looser than the 0.05 mm the test checks
    p.n_points = 1000;
    c.laser_plane = p;
    c.plane_date = "test";
  }
  save_calib(calib_file(cfg), c);
}

nlohmann::json read_json(const fs::path& f) {
  std::ifstream in(f);
  nlohmann::json j;
  in >> j;
  return j;
}
}  // namespace

TEST(CliOffline, ListPairsParsesFolderNames) {
  TmpDir t("list");
  for (const char* n : {"0001_calib_0", "0002_laser_on_step003_1", "0003_laser_off_step003_1", "0004_marker_step003_0",
                        ".0005_calib_0.tmp", "profiles", "0006_bogus_0"})
    fs::create_directories(t.p / n);
  const auto pairs = list_pairs(t.p);
  ASSERT_EQ(pairs.size(), 4u);
  EXPECT_EQ(pairs[0].type, FrameType::Calib);
  EXPECT_EQ(pairs[0].step, -1);
  EXPECT_EQ(pairs[1].type, FrameType::LaserOn);
  EXPECT_EQ(pairs[1].step, 3);
  EXPECT_EQ(pairs[1].index, 1);
  EXPECT_EQ(pairs[2].type, FrameType::LaserOff);
  EXPECT_EQ(pairs[3].type, FrameType::Marker);
  const auto g = group_stops(pairs);
  ASSERT_EQ(g.size(), 1u);
  ASSERT_EQ(g.at(3).size(), 1u);
  EXPECT_EQ(g.at(3).at(1).off.filename(), "0003_laser_off_step003_1");
}

TEST(CliOffline, GroupStopsDoesNotPairLaserOnWithOffFromAnEarlierRun) {
  TmpDir t("regroup");
  // Run 1 (step 2, n=3) complete; a calib pair; run 2 (re-take of step 2) failed after laser_off index 0; then a
  // complete run of step 4 directly followed by a complete re-take of step 4.
  for (const char* n : {"0001_laser_on_step002_0", "0002_laser_on_step002_1", "0003_laser_on_step002_2",
                        "0004_laser_off_step002_0", "0005_laser_off_step002_1", "0006_laser_off_step002_2",
                        "0007_marker_step002_0", "0008_calib_0", "0009_laser_on_step002_0", "0010_laser_on_step002_1",
                        "0011_laser_on_step002_2", "0012_laser_off_step002_0", "0013_laser_on_step004_0",
                        "0014_laser_off_step004_0", "0015_laser_on_step004_0", "0016_laser_off_step004_0",
                        "0017_laser_on_step005_0"})
    fs::create_directories(t.p / n);
  const auto g = group_stops(list_pairs(t.p));
  ASSERT_EQ(g.at(2).size(), 1u);   // indices 1 and 2: new laser_on, only an old laser_off -> dropped
  EXPECT_EQ(g.at(2).at(0).on.filename(), "0009_laser_on_step002_0");
  EXPECT_EQ(g.at(2).at(0).off.filename(), "0012_laser_off_step002_0");
  ASSERT_EQ(g.at(4).size(), 1u);
  EXPECT_EQ(g.at(4).at(0).on.filename(), "0015_laser_on_step004_0");
  EXPECT_EQ(g.at(4).at(0).off.filename(), "0016_laser_off_step004_0");
  ASSERT_EQ(g.at(5).size(), 1u);   // no laser_off at all: kept without one
  EXPECT_TRUE(g.at(5).at(0).off.empty());
}

TEST(CliOffline, ProfileWritesPointsOnThePlane) {
  TmpDir t("profile");
  const Config cfg = offline_config(t.p);
  const auto rig = test::make_rig(true);
  const fs::path session = make_laser_session(cfg, rig);
  write_rig_calib(cfg, rig, true);
  ASSERT_EQ(run_profile(cfg, session, std::nullopt), kExitOk);
  const auto pts = read_ply(session / "profiles" / "step000.ply");
  const auto stats = read_json(session / "profiles" / "step000.json");
  std::printf("profile: %zu points, two_cam %d, one_cam0 %d, one_cam1 %d, rejected %d, drift %.5f mm\n", pts.size(),
              stats["two_cam"].get<int>(), stats["one_cam0"].get<int>(), stats["one_cam1"].get<int>(),
              stats["rejected_plane"].get<int>(), stats["plane_drift_mm"].get<double>());
  ASSERT_GT(pts.size(), 1000u);   // ~780 rows x 2 index pairs
  EXPECT_GT(stats["two_cam"].get<int>(), 1400);
  EXPECT_EQ(stats["rejected_plane"].get<int>(), 0);
  double worst = 0;
  for (const auto& p : pts) {
    const double d = std::abs(signed_distance(rig.plane, cv::Vec3d(p.X[0], p.X[1], p.X[2])));
    worst = std::max(worst, d);
  }
  std::printf("worst distance to plane %.5f mm\n", worst);
  EXPECT_LT(worst, 0.05);
  // --step selects one stop; an unknown step fails.
  EXPECT_EQ(run_profile(cfg, session, 0), kExitOk);
  EXPECT_EQ(run_profile(cfg, session, 7), kExitFail);
}

TEST(CliOffline, ProfileWithoutPlaneUsesTwoCameraPoints) {
  TmpDir t("profile_noplane");
  const Config cfg = offline_config(t.p);
  const auto rig = test::make_rig(true);
  const fs::path session = make_laser_session(cfg, rig);
  write_rig_calib(cfg, rig, false);
  ASSERT_EQ(run_profile(cfg, session, std::nullopt), kExitOk);
  const auto stats = read_json(session / "profiles" / "step000.json");
  EXPECT_GT(stats["two_cam"].get<int>(), 1000);
  EXPECT_EQ(stats["one_cam0"].get<int>() + stats["one_cam1"].get<int>(), 0);
}

TEST(CliOffline, ProfileWithoutCalibReturns5) {
  TmpDir t("profile_nocalib");
  const Config cfg = offline_config(t.p);
  const auto rig = test::make_rig(true);
  const fs::path session = make_laser_session(cfg, rig);
  EXPECT_EQ(run_profile(cfg, session, std::nullopt), kExitNoCalib);
  EXPECT_FALSE(fs::exists(session / "profiles" / "step000.ply"));
  EXPECT_EQ(run_fit_plane(cfg, session), kExitNoCalib);
}

TEST(CliOffline, FitPlaneRecoversRigPlane) {
  TmpDir t("fit_plane");
  const Config cfg = offline_config(t.p);
  const auto rig = test::make_rig(true);
  const fs::path session = make_laser_session(cfg, rig);
  write_rig_calib(cfg, rig, false);
  ASSERT_EQ(run_fit_plane(cfg, session), kExitOk);
  const CalibFile c = load_calib(calib_file(cfg));
  ASSERT_TRUE(c.laser_plane.has_value());
  const Plane& p = *c.laser_plane;
  const double sgn = p.n.dot(rig.plane.n) < 0 ? -1 : 1;
  std::printf("plane n (%.6f %.6f %.6f) d %.4f rms %.5f mm (true n (%.4f %.4f %.4f) d %.4f)\n", p.n[0], p.n[1], p.n[2],
              p.d, p.rms_mm, rig.plane.n[0], rig.plane.n[1], rig.plane.n[2], rig.plane.d);
  EXPECT_LT(cv::norm(sgn * p.n - rig.plane.n), 1e-3);
  EXPECT_NEAR(sgn * p.d, rig.plane.d, 0.1);
  EXPECT_FALSE(c.plane_date.empty());
}

TEST(CliOffline, CalibrateWritesCalibWithNullPlane) {
  TmpDir t("calibrate");
  const Config cfg = offline_config(t.p);
  // An old calibration with a plane: the new camera calibration must clear it.
  write_rig_calib(cfg, test::make_rig(true), true);
  Session s = Session::create(cfg.capture.sessions_dir, "calib", cfg, "test");
  const calibtest::Rig rig = calibtest::make_rig(true);
  const double tilts[5] = {-40, -20, 0, 20, 40}, yaws[5] = {-20, -10, 0, 10, 20};
  auto to16 = [](const cv::Mat& m8) {   // 8-bit render -> 10-bit frame (x4), saved as 16-bit PNG
    Image16 img(m8.cols, m8.rows);
    for (int y = 0; y < m8.rows; ++y)
      for (int x = 0; x < m8.cols; ++x) img.at(x, y) = uint16_t(m8.at<uint8_t>(y, x) * 4);
    return img;
  };
  for (int k = 0; k < 14; ++k) {
    const cv::Vec3d c(35 * std::sin(1.7 * k), 45 * std::cos(1.1 * k), 30 + 35 * std::sin(0.9 * k + 0.5));
    const calibtest::BoardPose p = calibtest::board_pose(cfg.board, c, tilts[k % 5], yaws[(k / 5 + k) % 5]);
    cv::Vec3d r, tv;
    calibtest::board_in_cam(p, rig.w0, r, tv);
    Image16 a = to16(render_charuco(cfg.board, rig.model.cam0, r, tv, 1.0, 100 + k));
    calibtest::board_in_cam(p, rig.w1, r, tv);
    Image16 b = to16(render_charuco(cfg.board, rig.model.cam1, r, tv, 1.0, 200 + k));
    s.save_pair(pair_of(std::move(a), std::move(b)), {FrameType::Calib, -1, 0, 2000, 1, 10});
  }
  ASSERT_EQ(run_calibrate(cfg, s.dir()), kExitOk);
  const fs::path cf = calib_file(cfg);
  const auto j = read_json(cf);
  ASSERT_TRUE(j.contains("laser_plane"));
  EXPECT_TRUE(j["laser_plane"].is_null());
  const CalibFile c = load_calib(cf);
  EXPECT_FALSE(c.laser_plane.has_value());
  EXPECT_NEAR(c.baseline_mm, cv::norm(rig.model.T), 1.0);
  // Report and overlays in <calib_dir>/<timestamp>/, previous calib.json kept.
  int reports = 0, report_json = 0, overlays = 0, kept = 0;
  for (const auto& e : fs::recursive_directory_iterator(cfg.capture.calib_dir)) {
    const std::string n = e.path().filename().string();
    reports += n == "calib_report.txt";
    overlays += n.rfind("overlay_", 0) == 0;
    report_json += n == "calib_report.json";
    kept += n.rfind("calib_", 0) == 0 && e.path().extension() == ".json" && n != "calib_report.json";
  }
  EXPECT_EQ(reports, 1);
  EXPECT_EQ(report_json, 1);   // the same report for the web UI
  EXPECT_EQ(overlays, 28);
  EXPECT_EQ(kept, 1);
}

TEST(CliOffline, CalibrateWithTooFewPairsWritesReportAndReturns4) {
  TmpDir t("calibrate_few");
  const Config cfg = offline_config(t.p);
  Session s = Session::create(cfg.capture.sessions_dir, "calib", cfg, "test");
  const Image16 blank(1456, 1088, 100);
  for (int k = 0; k < 2; ++k) s.save_pair(pair_of(blank, blank), {FrameType::Calib, -1, 0, 2000, 1, 10});
  EXPECT_EQ(run_calibrate(cfg, s.dir()), kExitCalib);
  EXPECT_FALSE(fs::exists(calib_file(cfg)));
  int reports = 0;
  for (const auto& e : fs::recursive_directory_iterator(cfg.capture.calib_dir))
    reports += e.path().filename() == "calib_report.txt";
  EXPECT_EQ(reports, 1);
}

TEST(CliOffline, SessionNewAndCameraIds) {
  TmpDir t("session");
  const Config cfg = offline_config(t.p);
  ASSERT_EQ(run_session_new(cfg, "demo"), kExitOk);
  const Session s = Session::current(cfg.capture.sessions_dir);
  record_camera_ids(s.dir(), "/base/axi/pcie@120000/rp1/i2c@88000/imx296@1a", "/base/axi/pcie@120000/rp1/i2c@80000/imx296@1a");
  record_camera_ids(s.dir(), "other0", "other1");   // differs: warns, keeps the first
  const auto j = read_json(s.dir() / "session.json");
  EXPECT_EQ(j["camera_ids"]["cam0"], "/base/axi/pcie@120000/rp1/i2c@88000/imx296@1a");
  EXPECT_EQ(j["name"], "demo");
  EXPECT_EQ(run_session_list(cfg), kExitOk);
}

TEST(CliOffline, SessionUseSelectsExisting) {
  TmpDir t("session_use");
  const Config cfg = offline_config(t.p);
  ASSERT_EQ(run_session_new(cfg, "first"), kExitOk);
  const fs::path first = Session::current(cfg.capture.sessions_dir).dir();
  ASSERT_EQ(run_session_new(cfg, "second"), kExitOk);
  EXPECT_NE(Session::current(cfg.capture.sessions_dir).dir(), first);
  EXPECT_EQ(run_session_use(cfg, first.filename().string()), kExitOk);
  EXPECT_EQ(Session::current(cfg.capture.sessions_dir).dir(), first);
  EXPECT_THROW(run_session_use(cfg, "missing"), CaptureError);
  EXPECT_THROW(run_session_use(cfg, "../sessions"), CaptureError);
}

TEST(CliOffline, HwLockIsExclusive) {
  TmpDir t("hwlock");
  const fs::path f = t.p / "hw.lock";
  {
    HwLock a(f);
    EXPECT_THROW(HwLock b(f), HwBusyError);
  }
  HwLock c(f);   // released with a
  EXPECT_THROW(HwLock d(t.p / "nodir" / "hw.lock"), HardwareError);
}

TEST(CliOffline, CaptureSessionOptionOverridesCurrent) {
  TmpDir t("capture_session");
  const Config cfg = offline_config(t.p);   // no current session at all
  try {
    run_stop_set(cfg, 0, 1, t.p / "nope");
    FAIL() << "no throw";
  } catch (const CaptureError& e) {
    EXPECT_NE(std::string(e.what()).find("not a session"), std::string::npos) << e.what();
  }
  try {
    run_calib_pair(cfg, t.p / "nope");
    FAIL() << "no throw";
  } catch (const CaptureError& e) {
    EXPECT_NE(std::string(e.what()).find("not a session"), std::string::npos) << e.what();
  }
}
