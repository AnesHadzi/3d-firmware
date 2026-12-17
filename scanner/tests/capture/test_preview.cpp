#include <gtest/gtest.h>
#include <chrono>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <thread>
#include <nlohmann/json.hpp>
#include "camera/fake_camera.hpp"
#include "capture/preview.hpp"
#include "common/errors.hpp"
#include "io/fake_pulse_source.hpp"
#include "storage/session.hpp"
namespace fs = std::filesystem;
using nlohmann::json;
using namespace scanner;
using namespace std::chrono_literals;
using clk = std::chrono::steady_clock;
namespace {
struct TmpDir {
  fs::path p;
  TmpDir() { char t[] = "/tmp/scanner_preview_XXXXXX"; p = mkdtemp(t); }
  ~TmpDir() { std::error_code ec; fs::remove_all(p, ec); }
};
std::string slurp(const fs::path& f) {
  std::ifstream in(f, std::ios::binary);
  return std::string(std::istreambuf_iterator<char>(in), {});
}
void write(const fs::path& f, const std::string& s) {   // atomic, like the server
  const fs::path tmp = f.string() + ".tmp";
  { std::ofstream(tmp, std::ios::trunc) << s; }
  fs::rename(tmp, f);
}
// Checkerboard (sharp) or flat gray, 60 x 40.
Image16 pattern(bool sharp, uint16_t hi = 800, uint16_t lo = 200) {
  Image16 img(60, 40, 500);
  if (sharp)
    for (int y = 0; y < img.height; ++y)
      for (int x = 0; x < img.width; ++x) img.at(x, y) = ((x / 2 + y / 2) % 2) ? hi : lo;
  return img;
}
struct Rig {
  FakeCamera c0{0, "cam0"}, c1{1, "cam1"};
  FakePin laser, led;
  FakePulseSource pulses{c0, c1, laser, led};
  TmpDir tmp;
  PreviewOptions o;
  Rig() {
    o.dir = tmp.p / "preview";
    o.save_dir = tmp.p / "frames";
    o.max_fps = 50;
    o.frame_timeout = 500ms;
    o.idle_exit = 5000ms;
    auto src = [](int, bool, bool) { return pattern(true); };
    c0.set_image_source(src);
    c1.set_image_source(src);
    CameraSettings s;
    c0.start(s);
    c1.start(s);
  }
  // Runs the preview on a thread until done() or the deadline; returns the exception text, "" if none.
  std::string run_until(const std::function<bool()>& done, std::chrono::milliseconds limit = 3000ms,
                        PreviewControl init = {}) {
    const auto end = clk::now() + limit;
    try {
      run_preview(c0, c1, pulses, o, init, [&] { return done() || clk::now() > end; });
    } catch (const std::exception& e) {
      return e.what();
    }
    return "";
  }
};
}  // namespace

TEST(Preview, ImageStats) {
  Image16 img(10, 10, 100);
  img.at(0, 0) = 1023;
  const ImageStats s = image_stats(img);
  EXPECT_EQ(s.clipped, 1);
  EXPECT_EQ(s.p99, 100);
  EXPECT_NEAR(s.mean, (99 * 100 + 1023) / 100.0, 1e-9);
}

TEST(Preview, SharpnessRanksSharpAboveFlat) {
  EXPECT_GT(sharpness(pattern(true)), 1000.0);
  EXPECT_NEAR(sharpness(pattern(false)), 0.0, 1e-9);
  EXPECT_EQ(sharpness(Image16(2, 2, 5)), 0.0);   // too small: no crash
}

TEST(Preview, ViewIsHalfSizeWithClippedRed) {
  Image16 img(60, 40, 400);
  for (int y = 0; y < 40; ++y)
    for (int x = 0; x < 4; ++x) img.at(x, y) = 1023;   // clipped band at the sensor's left edge
  const cv::Mat g = preview_view(img);   // default: plain gray, no marking
  ASSERT_EQ(g.type(), CV_8UC1);
  EXPECT_EQ(g.at<uint8_t>(10, 0), 255);   // clipped band at the left edge (row 10, column 0)
  EXPECT_EQ(g.at<uint8_t>(10, 15), 100);
  const cv::Mat v = preview_view(img, true);
  ASSERT_EQ(v.type(), CV_8UC3);
  EXPECT_EQ(v.cols, 30);   // not rotated: half the sensor size
  EXPECT_EQ(v.rows, 20);
  const cv::Vec3b left = v.at<cv::Vec3b>(10, 0), mid = v.at<cv::Vec3b>(10, 15);
  EXPECT_EQ(left, cv::Vec3b(0, 0, 255));
  EXPECT_EQ(mid, cv::Vec3b(100, 100, 100));
}

TEST(Preview, ParseControlKeepsBaseAndClamps) {
  const PreviewControl base{3000, 2.0, 4};
  PreviewControl c = parse_preview_control("not json", base);
  EXPECT_EQ(c.exp_us, 3000);
  c = parse_preview_control(R"({"exp_us": 1e9, "gain": 0.1, "save": 7})", base);
  EXPECT_EQ(c.exp_us, kPreviewMaxExpUs);
  EXPECT_EQ(c.gain, kPreviewMinGain);
  EXPECT_EQ(c.save, 7);
  c = parse_preview_control(R"({"exp_us": "fast", "save": 1.5})", base);
  EXPECT_EQ(c.exp_us, 3000);
  EXPECT_EQ(c.save, 4);
}

TEST(Preview, FpsDropsForLongExposures) {
  EXPECT_EQ(preview_fps(2000, 8), 8);
  EXPECT_NEAR(preview_fps(48000, 30), 20.0, 1e-9);
}

TEST(Preview, WritesViewsAndStats) {
  Rig r;
  const std::string err = r.run_until([&] {
    if (!fs::exists(r.o.dir / "stats.json")) return false;
    const json j = json::parse(slurp(r.o.dir / "stats.json"), nullptr, false);
    return !j.is_discarded() && !j["cams"][0].is_null() && !j["cams"][1].is_null() && !j["dt_us"].is_null();
  });
  EXPECT_EQ(err, "");
  EXPECT_FALSE(r.pulses.running());
  ASSERT_TRUE(fs::exists(r.o.dir / "cam0.jpg"));
  ASSERT_TRUE(fs::exists(r.o.dir / "cam1.jpg"));
  EXPECT_EQ(slurp(r.o.dir / "cam0.jpg").substr(0, 2), "\xFF\xD8");   // JPEG
  const json j = json::parse(slurp(r.o.dir / "stats.json"));
  EXPECT_GT(j["cams"][0]["sharpness"].get<double>(), 1000.0);
  EXPECT_EQ(j["cams"][1]["width"], 60);
  EXPECT_NEAR(j["dt_us"].get<double>(), 20.0, 1e-6);   // FakePulseSource skew
  EXPECT_FALSE(r.laser.get());
  EXPECT_FALSE(r.led.get());
}

TEST(Preview, SaveCounterWritesFullPair) {
  Rig r;
  fs::create_directories(r.o.dir);
  int phase = 0;
  const std::string err = r.run_until([&] {
    if (phase == 0 && fs::exists(r.o.dir / "stats.json")) {
      std::this_thread::sleep_for(50ms);   // both cameras delivered
      write(r.o.dir / "control.json", R"({"exp_us": 2000, "gain": 1, "save": 1})");
      phase = 1;
    }
    return phase == 1 && fs::exists(r.o.save_dir) && std::distance(fs::directory_iterator(r.o.save_dir), {}) == 2;
  });
  EXPECT_EQ(err, "");
  ASSERT_TRUE(fs::exists(r.o.save_dir)) << slurp(r.o.dir / "stats.json") << " | " << slurp(r.o.dir / "control.json");
  int n = 0;
  for (const auto& e : fs::directory_iterator(r.o.save_dir)) {
    const Image16 img = read_png16(e.path());
    EXPECT_EQ(img.width, 60);
    EXPECT_EQ(img.at(0, 0), 200);   // full resolution, values unchanged
    ++n;
  }
  EXPECT_EQ(n, 2);
}

TEST(Preview, GainChangeRestartsCameras) {
  Rig r;
  fs::create_directories(r.o.dir);
  write(r.o.dir / "control.json", R"({"exp_us": 2000, "gain": 1, "save": 0})");
  bool sent = false;
  const std::string err = r.run_until([&] {
    if (!sent && fs::exists(r.o.dir / "stats.json")) {
      std::this_thread::sleep_for(20ms);   // a new mtime
      write(r.o.dir / "control.json", R"({"exp_us": 2000, "gain": 4, "save": 0})");
      sent = true;
    }
    return sent && r.c0.settings().gain == 4.0 && r.c1.settings().gain == 4.0;
  });
  EXPECT_EQ(err, "");
  EXPECT_EQ(r.c0.settings().gain, 4.0);
  EXPECT_TRUE(r.c0.started());
}

TEST(Preview, ExitsWhenThePageGoesIdle) {
  Rig r;
  r.o.idle_exit = 300ms;   // nobody touches `alive`
  const auto t0 = clk::now();
  EXPECT_EQ(r.run_until([] { return false; }, 5000ms), "");
  EXPECT_LT(clk::now() - t0, 2000ms);
  EXPECT_FALSE(r.pulses.running());
}

TEST(Preview, SilentCameraIsReported) {
  Rig r;
  r.c1.set_dead(true);
  const std::string err = r.run_until([] { return false; }, 5000ms);
  EXPECT_NE(err.find("no frames from cam1"), std::string::npos) << err;
  EXPECT_FALSE(r.pulses.running());
}

TEST(Preview, ZoomShowsTheMiddleQuarterAtFullResolution) {
  Image16 img(60, 40, 400);
  img.at(30, 20) = 800;   // the sensor's middle pixel
  const cv::Mat z = preview_view(img, false, true);
  ASSERT_EQ(z.cols, 30);
  ASSERT_EQ(z.rows, 20);
  EXPECT_EQ(z.at<uint8_t>(10, 15), 200);   // sensor (30, 20) -> view (15, 10), not averaged with its neighbors
  EXPECT_EQ(z.at<uint8_t>(10, 14), 100);
  const cv::Mat c = preview_view(img, true, true);
  ASSERT_EQ(c.type(), CV_8UC3);
}
