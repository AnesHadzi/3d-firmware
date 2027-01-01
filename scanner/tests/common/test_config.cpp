#include <gtest/gtest.h>
#include <unistd.h>
#include "common/config.hpp"
#include "common/errors.hpp"
#include "storage/config_json.hpp"
#include <cmath>
#include <fstream>
#include <nlohmann/json.hpp>
using namespace scanner;
static std::filesystem::path write_tmp(const std::string& s) {
  auto p = std::filesystem::temp_directory_path() / ("cfg_" + std::to_string(getpid()) + ".json")   /* tests run in parallel, one process each */;
  std::ofstream(p) << s; return p;
}
TEST(Config, DefaultsWhenEmptyObject) {
  auto c = load_config(write_tmp("{}"));
  EXPECT_DOUBLE_EQ(c.capture.fps, 10);
  EXPECT_DOUBLE_EQ(c.board.square_x_mm, 22.0);
  EXPECT_EQ(c.io.laser_gpio, 23);
}
TEST(Config, UnknownKeyIsErrorNamingKey) {
  try { load_config(write_tmp(R"({"capture":{"exposure":3}})")); FAIL(); }
  catch (const ConfigError& e) { EXPECT_NE(std::string(e.what()).find("capture.exposure"), std::string::npos); }
}
TEST(Config, UnknownSectionIsError) {
  try { load_config(write_tmp(R"({"captur":{}})")); FAIL(); }
  catch (const ConfigError& e) { EXPECT_NE(std::string(e.what()).find("captur"), std::string::npos); }
}
TEST(Config, TypeErrorNamesKey) {
  try { load_config(write_tmp(R"({"io":{"laser_gpio":"x"}})")); FAIL(); }
  catch (const ConfigError& e) { EXPECT_NE(std::string(e.what()).find("io.laser_gpio"), std::string::npos); }
}
TEST(Config, MissingFileIsErrorNamingPath) {
  try { load_config("/nonexistent/scanner.json"); FAIL(); }
  catch (const ConfigError& e) { EXPECT_NE(std::string(e.what()).find("/nonexistent/scanner.json"), std::string::npos); }
}
TEST(Config, ShippedDefaultFileLoads) {
  Config c;
  ASSERT_NO_THROW(c = load_config(std::filesystem::path(SCANNER_TEST_DATA) / "../../config/scanner.json"));
  EXPECT_TRUE(std::isnan(c.peaks.sat_max_fwhm));
  EXPECT_EQ(c.peaks.method, PeakMethod::Steger);
  EXPECT_DOUBLE_EQ(c.board.square_x_mm, 15.04);   // the board that comes with the scanner
  EXPECT_DOUBLE_EQ(c.board.square_y_mm, 15.04);
}
// The shipped file is where a user sees what can be set: it names every setting, and none that is gone.
TEST(Config, ShippedDefaultFileNamesEverySetting) {
  const auto file = std::filesystem::path(SCANNER_TEST_DATA) / "../../config/scanner.json";
  const nlohmann::json shipped = nlohmann::json::parse(std::ifstream(file)), all = config_to_json(load_config(file));
  auto keys = [](const nlohmann::json& j) {
    std::vector<std::string> k;
    for (const auto& [section, values] : j.items())
      for (const auto& [name, value] : values.items()) k.push_back(section + "." + name);
    return k;
  };
  EXPECT_EQ(keys(shipped), keys(all));
}
TEST(Config, EnumsParse) {
  auto c = load_config(write_tmp(R"({"peaks":{"method":"gauss3"},"profile":{"line_axis":"rows"}})"));
  EXPECT_EQ(c.peaks.method, PeakMethod::Gauss3);
  EXPECT_EQ(c.profile.line_axis, LineAxis::Rows);
  EXPECT_THROW(load_config(write_tmp(R"({"peaks":{"method":"bogus"}})")), ConfigError);
  c = load_config(write_tmp(R"({"peaks":{"method":"steger","steger_sigma":2.5}})"));
  EXPECT_EQ(c.peaks.method, PeakMethod::Steger);
  EXPECT_DOUBLE_EQ(c.peaks.steger_sigma, 2.5);
  EXPECT_THROW(load_config(write_tmp(R"({"peaks":{"steger_sigma":0}})")), ConfigError);
  EXPECT_TRUE(std::isnan(c.peaks.steger_along));   // a scanner.json from before it: the same as steger_sigma
  EXPECT_DOUBLE_EQ(load_config(write_tmp(R"({"peaks":{"steger_along":0}})")).peaks.steger_along, 0);
  EXPECT_THROW(load_config(write_tmp(R"({"peaks":{"steger_along":0.2}})")), ConfigError);
  EXPECT_THROW(load_config(write_tmp(R"({"peaks":{"steger_along":9}})")), ConfigError);
  EXPECT_EQ(c.peaks.line_pieces, 0);   // off unless asked for
  EXPECT_EQ(load_config(write_tmp(R"({"peaks":{"line_pieces":4}})")).peaks.line_pieces, 4);
  EXPECT_THROW(load_config(write_tmp(R"({"peaks":{"line_pieces":1}})")), ConfigError);
  EXPECT_THROW(load_config(write_tmp(R"({"peaks":{"line_pieces":5}})")), ConfigError);
  EXPECT_DOUBLE_EQ(load_config(write_tmp(R"({"turntable":{"crop_z_min_mm":-1}})")).turntable.drop_disc_mm, 0.8);   // the scanners' own files have -1
  EXPECT_THROW(load_config(write_tmp(R"({"turntable":{"drop_disc_mm":-1}})")), ConfigError);
  EXPECT_DOUBLE_EQ(c.peaks.laser_off_threshold, 20);   // a scanner.json from before it gets it
  EXPECT_TRUE(c.capture.auto_exposure);
  EXPECT_FALSE(load_config(write_tmp(R"({"capture":{"auto_exposure":false}})")).capture.auto_exposure);
  EXPECT_DOUBLE_EQ(load_config(write_tmp(R"({"peaks":{"laser_off_threshold":0}})")).peaks.laser_off_threshold, 0);
  EXPECT_THROW(load_config(write_tmp(R"({"peaks":{"laser_off_threshold":-1}})")), ConfigError);
}
TEST(Config, WebBench) {
  EXPECT_TRUE(load_config(write_tmp("{}")).web.bench);   // prototypes: on unless switched off
  EXPECT_FALSE(load_config(write_tmp(R"({"web":{"bench":false}})")).web.bench);
}
TEST(Config, SettingsThatAreGoneAreIgnored) {   // a settings file on a scanner outlives the updates
  EXPECT_NO_THROW(load_config(write_tmp(R"({"capture":{"rotate_deg":0,"frames_per_set":3,"rgb_camera":false},
    "peaks":{"roi_z_min_mm":250,"roi_z_max_mm":520},
    "profile":{"plane_reject_sigma":3.0,"plane_reject_mm":0.5,"swept_laser":false,"ransac_inlier_mm":0.1,"ransac_iters":500},
    "turntable":{"min_step_deg":0.08,"wobble_smooth_s":0.4,"roi_extra_mm":20.0}})")));
}

TEST(Config, ServoProbeExposureDefaultsTo16msAndZeroTurnsItOff) {
  EXPECT_DOUBLE_EQ(load_config(write_tmp("{}")).io.servo_probe_exposure_us, 16000);
  EXPECT_DOUBLE_EQ(load_config(write_tmp(R"({"io":{"servo_probe_exposure_us":0}})")).io.servo_probe_exposure_us, 0);
  EXPECT_THROW(load_config(write_tmp(R"({"io":{"servo_probe_exposure_us":-1}})")), ConfigError);
}
TEST(Config, ServoScanCyclesDefaultsToThreeAndNeedsAtLeastOne) {
  EXPECT_EQ(load_config(write_tmp("{}")).io.servo_scan_cycles, 3);
  EXPECT_EQ(load_config(write_tmp(R"({"io":{"servo_scan_cycles":1}})")).io.servo_scan_cycles, 1);
  EXPECT_THROW(load_config(write_tmp(R"({"io":{"servo_scan_cycles":0}})")), ConfigError);
}
TEST(Config, ServoPwmFrequencyDefaultsTo50HzAndTakesUpTo333) {
  EXPECT_DOUBLE_EQ(load_config(write_tmp("{}")).io.servo_pwm_hz, 50);
  EXPECT_DOUBLE_EQ(load_config(write_tmp(R"({"io":{"servo_pwm_hz":200}})")).io.servo_pwm_hz, 200);
  EXPECT_THROW(load_config(write_tmp(R"({"io":{"servo_pwm_hz":49}})")), ConfigError);
  EXPECT_THROW(load_config(write_tmp(R"({"io":{"servo_pwm_hz":334}})")), ConfigError);
}
TEST(Config, PoseMinArcDefaultsTo90DegAndStaysInsideACircle) {
  EXPECT_DOUBLE_EQ(load_config(write_tmp("{}")).turntable.pose_min_arc_deg, 90);
  EXPECT_DOUBLE_EQ(load_config(write_tmp(R"({"turntable":{"pose_min_arc_deg":0}})")).turntable.pose_min_arc_deg, 0);
  EXPECT_THROW(load_config(write_tmp(R"({"turntable":{"pose_min_arc_deg":360}})")), ConfigError);
}

TEST(Config, ScanTiltsAreAListOfAnglesWithinLimits) {
  EXPECT_TRUE(load_config(write_tmp("{}")).motor.scan_tilts_deg.empty());
  EXPECT_EQ(load_config(write_tmp("{}")).motor.tilt_scan_cycles, 1);
  const auto c = load_config(write_tmp(R"({"motor":{"scan_tilts_deg":[15,-24.5],"tilt_scan_cycles":2}})"));
  EXPECT_EQ(c.motor.scan_tilts_deg, (std::vector<double>{15, -24.5}));
  EXPECT_EQ(c.motor.tilt_scan_cycles, 2);
  EXPECT_EQ(c.motor.tilt_min_deg, -30);
  EXPECT_EQ(load_config(write_tmp(R"({"motor":{"tilt_max_deg":45,"scan_tilts_deg":[40]}})")).motor.scan_tilts_deg, std::vector<double>{40});
  for (const char* bad : {R"({"motor":{"scan_tilts_deg":[0]}})", R"({"motor":{"scan_tilts_deg":[31]}})", R"({"motor":{"scan_tilts_deg":[4]}})", R"({"motor":{"tilt_min_deg":1}})", R"({"motor":{"tilt_max_deg":91}})", R"({"motor":{"scan_tilts_deg":[5,10,15,20,25]}})",
                          R"({"motor":{"scan_tilts_deg":15}})", R"({"motor":{"scan_tilts_deg":["a"]}})", R"({"motor":{"tilt_scan_cycles":0}})"})
    EXPECT_THROW(load_config(write_tmp(bad)), ConfigError) << bad;
}

TEST(Config, TheServerStartsWithDefaultsWhenTheFileIsBroken) {
  const auto f = std::filesystem::temp_directory_path() / ("cfg_broken_" + std::to_string(::getpid()) + ".json");
  std::ofstream(f) << R"({"peaks": {"method": "tomorrow"}, "motor": {"step_deg": 24}})";
  std::string error;
  EXPECT_EQ(load_config_or_defaults(f, error).motor.step_deg, Config{}.motor.step_deg);
  EXPECT_NE(error.find("peaks.method"), std::string::npos) << error;
  std::ofstream(f) << R"({"motor": {"step_deg": 24}})";
  EXPECT_EQ(load_config_or_defaults(f, error).motor.step_deg, 24);
  EXPECT_EQ(error, "");
  std::filesystem::remove(f);
}
