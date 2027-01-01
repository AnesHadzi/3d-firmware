#include <gtest/gtest.h>
#include <fstream>
#include <opencv2/calib3d.hpp>
#include "../turntable/rig_fixture.hpp"
#include "calib/calib_checks.hpp"
#include "common/errors.hpp"
#include "turntable/camera_drift.hpp"
using namespace scanner;
namespace fs = std::filesystem;
namespace {
BoardConfig board() { BoardConfig b; b.cols = 8; b.rows = 11; b.square_x_mm = b.square_y_mm = 15.04; return b; }
// The corners of a board lying on the disc, as these cameras see them (with a little noise).
std::pair<Detection, Detection> see(const StereoModel& m, int corners = 70) {
  std::vector<int> ids;
  for (int i = 0; i < corners; ++i) ids.push_back(i);
  const auto pts = object_points(board(), ids);
  const cv::Vec3d rv(2.6, 0.2, 0.1), t(-45, -40, 265);
  cv::Mat rv1, t1;
  cv::composeRT(rv, t, rot_log(m.R), m.T, rv1, t1);
  std::pair<Detection, Detection> d;
  cv::projectPoints(pts, rv, t, m.cam0.K, m.cam0.dist, d.first.corners);
  cv::projectPoints(pts, rv1, t1, m.cam1.K, m.cam1.dist, d.second.corners);
  cv::RNG rng(5);
  for (auto* c : {&d.first.corners, &d.second.corners}) for (auto& p : *c) p += cv::Point2f(float(rng.gaussian(0.05)), float(rng.gaussian(0.05)));
  d.first.ids = d.second.ids = ids;
  return d;
}
StereoModel turned(const cv::Vec3d& deg) { return turn_cam1(testrig::stereo(), deg * (CV_PI / 180)); }
CalibFile calib() {
  CalibFile c;
  c.created = "2027-01-01T00:44:25+0000";
  c.turntable = TurntableCalib{};
  c.turntable->date = "2027-01-01T00:45:44+0000";
  c.turntable->center_offset_mm = {-2.49, -0.67};
  return c;
}
struct Dir { fs::path d = fs::temp_directory_path() / (std::string("scanner_checks_") + testing::UnitTest::GetInstance()->current_test_info()->name()); Dir() { fs::remove_all(d); fs::create_directories(d); } ~Dir() { fs::remove_all(d); } };
}  // namespace

TEST(CalibChecks, TheBoardIsMeasured) {
  const StereoModel calibrated = testrig::stereo();
  const BoardNumbers c = measure_board(calibrated, board(), {see(calibrated)});
  EXPECT_NEAR(c.size_pct, 0, 0.02);
  EXPECT_LT(c.lines_px, 0.1);
  EXPECT_EQ(c.corners, 70);
  StereoModel wide = calibrated;   // a baseline 0.3 % too long
  wide.T *= 1.003;
  EXPECT_NEAR(measure_board(wide, board(), {see(calibrated)}).size_pct, 0.3, 0.02);
  EXPECT_THROW(measure_board(calibrated, board(), {}), CalibError);
  EXPECT_THROW(measure_board(calibrated, board(), {see(calibrated, 15)}), CalibError);
  EXPECT_EQ(measure_board(calibrated, board(), {see(calibrated, 15), see(calibrated)}).corners, 70);   // the pair that shows enough
}

// The same pictures again: the same numbers, until something changes calib.json.
TEST(CalibChecks, ACalibrationThatWasChangedIsSeenOnItsOwnPictures) {
  Dir tmp;
  CalibFile c = calib();
  c.model = testrig::stereo();
  c.board = board();
  EXPECT_FALSE(check_cameras(tmp.d, c));   // made before the numbers were kept
  save_board_numbers(tmp.d, c, {see(c.model), see(c.model, 15)});
  save_calib(tmp.d / "calib.json", c);
  c = load_calib(tmp.d / "calib.json");
  const auto same = check_cameras(tmp.d, c);
  ASSERT_TRUE(same);
  EXPECT_TRUE(same->ok) << describe(*same);
  EXPECT_NEAR(same->now.size_pct, same->then.size_pct, 1e-6);
  EXPECT_NEAR(same->now.lines_px, same->then.lines_px, 1e-6);
  EXPECT_EQ(same->pictures, 2);
  for (const cv::Vec3d& deg : {cv::Vec3d(0.01, 0, 0), cv::Vec3d(0, 0.01, 0), cv::Vec3d(0, -0.01, 0), cv::Vec3d(0, 0, 0.05)}) {
    CalibFile changed = c;
    changed.model = turned(deg);
    EXPECT_FALSE(check_cameras(tmp.d, changed)->ok) << deg << " " << describe(*check_cameras(tmp.d, changed));
  }
  CalibFile next = c;
  next.created = "2027-01-02T00:00:00+0000";
  EXPECT_FALSE(check_cameras(tmp.d, next));
  std::ofstream(tmp.d / "board_corners.json") << "{broken";
  EXPECT_FALSE(check_cameras(tmp.d, c));
}

TEST(CalibChecks, ATurntableThatMovedIsSeen) {
  const TurntableCalib t = *calib().turntable;
  AxisPose a;   // white-ring-gear-20270101: in order
  a.tilt_deg = 0.64; a.shift_mm = {2.8, 0.6, -1.05};
  EXPECT_TRUE(check_turntable(t, a, 0.45).ok);
  EXPECT_FALSE(check_turntable(t, a, 0.9).ok);      // the dots do not fit
  a.tilt_deg = 1.798; a.shift_mm = {-1.763, -1.254, -3.492};   // 2027-01-01 10:15
  const TurntableCheck moved = check_turntable(t, a, 0.26);
  EXPECT_FALSE(moved.ok);
  EXPECT_NEAR(moved.height_mm, -3.492, 1e-9);
  a.tilt_deg = 0.2; a.shift_mm = {5, 0, 0};
  EXPECT_FALSE(check_turntable(t, a, 0.3).ok);
}

TEST(CalibChecks, TheLastLookAtTheTurntableIsKeptUntilItsNextCalibration) {
  Dir tmp;
  CalibFile c = calib();
  EXPECT_FALSE(last_turntable_check(tmp.d, c));
  note_check(tmp.d, c, TurntableCheck{false, 1.8, -0.4, -3.5, 0.26, 0.015, "2027-01-01T11:01:00+0000"});
  ASSERT_TRUE(last_turntable_check(tmp.d, c));
  EXPECT_FALSE(last_turntable_check(tmp.d, c)->ok);
  EXPECT_NEAR(last_turntable_check(tmp.d, c)->height_mm, -3.5, 1e-12);
  EXPECT_NEAR(last_turntable_check(tmp.d, c)->cam_turn_deg, 0.015, 1e-12);
  c.turntable->date = "2027-01-02T00:00:00+0000";
  EXPECT_FALSE(last_turntable_check(tmp.d, c));
}
