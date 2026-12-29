#include <gtest/gtest.h>
#include <fstream>
#include <nlohmann/json.hpp>
#include <opencv2/calib3d.hpp>
#include "calib/calib_file.hpp"
#include "common/errors.hpp"
using namespace scanner;
namespace fs = std::filesystem;

namespace {
fs::path fresh_dir(const std::string& name) {
  const fs::path d = fs::temp_directory_path() / ("calibfile_" + name + "_" +
                                                  std::to_string(::testing::UnitTest::GetInstance()->random_seed()));
  fs::remove_all(d);
  fs::create_directories(d);
  return d;
}
CalibFile sample() {
  CalibFile c;
  c.version = 1;
  c.created = "2026-12-07T15:30:00";
  c.software_version = "0.1.0";
  c.board.cols = 11; c.board.rows = 8; c.board.square_x_mm = 22.0; c.board.square_y_mm = 22.1;
  c.board.marker_ratio = 0.75; c.board.dictionary = "DICT_4X4_1000"; c.board.legacy_pattern = true;
  c.model.cam0.K = cv::Matx33d(1159.4, 0.1, 727.5, 0, 1160.2, 543.5, 0, 0, 1);
  c.model.cam0.dist = {-0.05, 0.01, 0.001, -0.002, 0.003};
  c.model.cam0.size = cv::Size(1456, 1088);
  c.model.cam1.K = cv::Matx33d(1158.1, 0, 720.25, 0, 1158.3, 540.75, 0, 0, 1);
  c.model.cam1.dist = {-0.04, 0.02, 0, 0, -0.001};
  c.model.cam1.size = cv::Size(1456, 1088);
  cv::Rodrigues(cv::Vec3d(0.01, 1.04, -0.02), c.model.R);
  c.model.T = cv::Vec3d(0.5, 206.98, 119.5);
  c.rms0 = 0.11; c.rms1 = 0.12; c.rms_stereo = 0.21; c.baseline_mm = 239.0; c.axis_angle_deg = 60.1;
  Plane p;
  p.n = cv::Vec3d(0.5, 0, -0.8660254037844386); p.d = 119.5; p.rms_mm = 0.021; p.n_points = 4321;
  c.laser_plane = p;
  c.plane_date = "2026-12-08";
  return c;
}
void expect_mat_eq(const cv::Matx33d& a, const cv::Matx33d& b) {
  for (int i = 0; i < 9; ++i) EXPECT_DOUBLE_EQ(a.val[i], b.val[i]) << i;
}
}  // namespace

TEST(CalibFile, RoundTripAllFields) {
  const fs::path f = fresh_dir("rt") / "calib.json";
  const CalibFile a = sample();
  save_calib(f, a);
  const CalibFile b = load_calib(f);
  EXPECT_EQ(b.version, a.version);
  EXPECT_EQ(b.created, a.created);
  EXPECT_EQ(b.software_version, a.software_version);
  EXPECT_EQ(b.board.cols, 11); EXPECT_EQ(b.board.rows, 8);
  EXPECT_DOUBLE_EQ(b.board.square_x_mm, 22.0); EXPECT_DOUBLE_EQ(b.board.square_y_mm, 22.1);
  EXPECT_DOUBLE_EQ(b.board.marker_ratio, 0.75);
  EXPECT_EQ(b.board.dictionary, "DICT_4X4_1000");
  EXPECT_TRUE(b.board.legacy_pattern);
  expect_mat_eq(b.model.cam0.K, a.model.cam0.K);
  expect_mat_eq(b.model.cam1.K, a.model.cam1.K);
  EXPECT_EQ(b.model.cam0.dist, a.model.cam0.dist);
  EXPECT_EQ(b.model.cam1.dist, a.model.cam1.dist);
  EXPECT_EQ(b.model.cam0.size, a.model.cam0.size);
  EXPECT_EQ(b.model.cam1.size, a.model.cam1.size);
  expect_mat_eq(b.model.R, a.model.R);
  for (int i = 0; i < 3; ++i) EXPECT_DOUBLE_EQ(b.model.T[i], a.model.T[i]);
  EXPECT_DOUBLE_EQ(b.rms0, a.rms0); EXPECT_DOUBLE_EQ(b.rms1, a.rms1); EXPECT_DOUBLE_EQ(b.rms_stereo, a.rms_stereo);
  EXPECT_DOUBLE_EQ(b.baseline_mm, a.baseline_mm); EXPECT_DOUBLE_EQ(b.axis_angle_deg, a.axis_angle_deg);
  ASSERT_TRUE(b.laser_plane.has_value());
  for (int i = 0; i < 3; ++i) EXPECT_DOUBLE_EQ(b.laser_plane->n[i], a.laser_plane->n[i]);
  EXPECT_DOUBLE_EQ(b.laser_plane->d, a.laser_plane->d);
  EXPECT_DOUBLE_EQ(b.laser_plane->rms_mm, a.laser_plane->rms_mm);
  EXPECT_EQ(b.laser_plane->n_points, a.laser_plane->n_points);
  EXPECT_EQ(b.plane_date, a.plane_date);
}

TEST(CalibFile, LayoutMatchesSpec) {
  const fs::path f = fresh_dir("layout") / "calib.json";
  save_calib(f, sample());
  std::ifstream in(f);
  const auto j = nlohmann::json::parse(in);
  for (const char* k : {"version", "created", "software_version", "board", "cam0", "cam1", "stereo", "laser_plane"})
    EXPECT_TRUE(j.contains(k)) << k;
  EXPECT_EQ(j["cam0"]["K"].size(), 9u);                       // row-major
  EXPECT_DOUBLE_EQ(j["cam0"]["K"][2].get<double>(), 727.5);
  EXPECT_DOUBLE_EQ(j["cam0"]["K"][5].get<double>(), 543.5);
  EXPECT_EQ(j["cam0"]["size"][0].get<int>(), 1456);
  EXPECT_EQ(j["board"]["dict"].get<std::string>(), "DICT_4X4_1000");
  EXPECT_EQ(j["laser_plane"]["date"].get<std::string>(), "2026-12-08");
}

TEST(CalibFile, SaveKeepsPreviousFile) {
  const fs::path dir = fresh_dir("keep");
  const fs::path f = dir / "calib.json";
  CalibFile old = sample();
  old.rms0 = 0.777;
  save_calib(f, old);
  CalibFile now = sample();
  now.rms0 = 0.111;
  save_calib(f, now);
  EXPECT_DOUBLE_EQ(load_calib(f).rms0, 0.111);
  std::vector<fs::path> kept;
  for (const auto& e : fs::directory_iterator(dir)) {
    const std::string n = e.path().filename().string();
    if (n.rfind("calib_", 0) == 0 && e.path().extension() == ".json") kept.push_back(e.path());
  }
  ASSERT_EQ(kept.size(), 1u);
  EXPECT_DOUBLE_EQ(load_calib(kept[0]).rms0, 0.777);
  // A third save keeps a second, distinct backup even within the same second.
  save_calib(f, now);
  int n = 0;
  for (const auto& e : fs::directory_iterator(dir)) n += e.path().filename().string().rfind("calib_", 0) == 0;
  EXPECT_EQ(n, 2);
}

TEST(CalibFile, MissingFileThrowsNamingPath) {
  const std::string p = "/nonexistent/dir/calib.json";
  try { load_calib(p); FAIL(); }
  catch (const CalibError& e) { EXPECT_NE(std::string(e.what()).find(p), std::string::npos) << e.what(); }
}

TEST(CalibFile, BrokenFileThrowsNamingPath) {
  const fs::path f = fresh_dir("broken") / "calib.json";
  std::ofstream(f) << R"({"version": 1, "board": {}})";
  try { load_calib(f); FAIL(); }
  catch (const CalibError& e) { EXPECT_NE(std::string(e.what()).find(f.string()), std::string::npos) << e.what(); }
}

TEST(CalibFile, NoLaserPlaneGivesNullopt) {
  const fs::path dir = fresh_dir("noplane");
  CalibFile c = sample();
  c.laser_plane.reset();
  save_calib(dir / "a.json", c);   // written as null
  EXPECT_FALSE(load_calib(dir / "a.json").laser_plane.has_value());
  nlohmann::json j;
  { std::ifstream in(dir / "a.json"); j = nlohmann::json::parse(in); }
  EXPECT_TRUE(j["laser_plane"].is_null());
  j.erase("laser_plane");          // key absent altogether
  std::ofstream(dir / "b.json") << j.dump();
  EXPECT_FALSE(load_calib(dir / "b.json").laser_plane.has_value());
}

TEST(CalibFile, FrameSizeMustMatchTheCalibration) {
  CalibFile c = sample();
  c.model.cam0.size = c.model.cam1.size = {1456, 1088};
  EXPECT_NO_THROW(require_frame_size(c, {1456, 1088}, {1456, 1088}));
  try { require_frame_size(c, {1088, 1456}, {1456, 1088}); FAIL(); }   // frame size changed after calibrating
  catch (const CalibError& e) { EXPECT_NE(std::string(e.what()).find("calibrate again"), std::string::npos) << e.what(); }
  EXPECT_THROW(require_frame_size(c, {1456, 1088}, {1088, 1456}), CalibError);
}

TEST(CalibFile, TurntableCalibrationRoundTrips) {
  CalibFile c = sample();
  TurntableCalib t;
  t.table = nominal_table({});
  t.table.dots[3].X += cv::Vec3d(0.1, -0.2, 0.05);
  t.rig_from_axis = Rigid{cv::Matx33d(0, -1, 0, 1, 0, 0, 0, 0, 1), cv::Vec3d(1, 2, 250)};
  t.ring_radius_mm = 87.46; t.rms_px = 0.07; t.frames = 300; t.turn_deg = 361; t.tilt_std_deg = 0.05; t.shift_std_mm = 0.04; t.date = "2026-12-16";
  t.dot_sights.assign(72, 40); t.dot_sights[5] = 7;
  t.center_offset_mm = {1.5, -2.0};
  t.disc_on_axis = Rigid{rot_exp({0.01, 0, 0}), {0.5, -0.25, 0.1}};
  t.tilt_axis = TiltAxis{{1, 40, 250}, {1, 0, 0}, 0.98, 0.05};
  t.cam1_fitted = true;
  c.turntable = t;
  const auto f = fs::temp_directory_path() / "scanner_calib_tt.json";
  save_calib(f, c);
  const CalibFile r = load_calib(f);
  ASSERT_TRUE(r.turntable.has_value());
  ASSERT_EQ(r.turntable->table.dots.size(), 72u);
  EXPECT_NEAR(r.turntable->table.dots[3].X[1], t.table.dots[3].X[1], 1e-9);
  EXPECT_TRUE(r.turntable->table.dots[18].large);
  EXPECT_NEAR(r.turntable->rig_from_axis.t[2], 250, 1e-9);
  EXPECT_NEAR(r.turntable->turn_deg, 361, 1e-9);
  EXPECT_NEAR(r.turntable->center_offset_mm[0], 1.5, 1e-9);
  EXPECT_NEAR(r.turntable->center_offset_mm[1], -2.0, 1e-9);
  EXPECT_TRUE(r.turntable->cam1_fitted);
  ASSERT_TRUE(r.turntable->disc_on_axis.has_value());
  EXPECT_NEAR(r.turntable->disc_on_axis->t[1], -0.25, 1e-9);
  EXPECT_NEAR(r.turntable->disc_on_axis->R(2, 1), std::sin(0.01), 1e-9);
  ASSERT_TRUE(r.turntable->tilt_axis.has_value());
  EXPECT_NEAR(r.turntable->tilt_axis->p[1], 40, 1e-9);
  EXPECT_NEAR(r.turntable->tilt_axis->scale, 0.98, 1e-9);
  EXPECT_NEAR(r.turntable->tilt_axis->residual_mm, 0.05, 1e-9);
  {   // a file from a version that still stored an image correction loads; the correction is ignored
    std::ifstream in(f);
    auto j = nlohmann::json::parse(in);
    j["turntable"]["field"] = nlohmann::json::array({{{"valid", true}}, {{"valid", true}}});
    j["turntable"]["rms_raw_px"] = 0.9;
    j["turntable"].erase("disc_on_axis");   // a calibration from before the machine axes
    j["turntable"].erase("tilt_axis");
    std::ofstream(f) << j.dump();
    EXPECT_FALSE(load_calib(f).turntable->disc_on_axis.has_value());
    EXPECT_FALSE(load_calib(f).turntable->tilt_axis.has_value());
    std::ofstream(f) << j.dump();
    EXPECT_NO_THROW(load_calib(f));
  }
  ASSERT_EQ(r.turntable->dot_sights.size(), 72u);
  EXPECT_EQ(r.turntable->dot_sights[5], 7);
  fs::remove(f);
  c.turntable.reset();
  save_calib(f, c);
  EXPECT_FALSE(load_calib(f).turntable.has_value());
  fs::remove(f);
}
