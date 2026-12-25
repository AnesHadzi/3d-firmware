// Temporary diagnostic (not part of the product): run the real turntable acquisition on snapshot pairs taken on the
// scanner (8-bit PNG = raw >> 2) and print what each step finds. Skipped unless DIAG_DIR is set.
#include <gtest/gtest.h>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <filesystem>
#include <opencv2/imgcodecs.hpp>
#include "calib/calib_file.hpp"
#include "common/config.hpp"
#include "turntable/track_config.hpp"
#include "turntable/dot_detect.hpp"
#include "turntable/tracker.hpp"
using namespace scanner;
namespace fs = std::filesystem;

namespace {
Image16 load_png(const fs::path& f) {
  const cv::Mat m = cv::imread(f.string(), cv::IMREAD_GRAYSCALE);
  if (m.empty()) throw std::runtime_error("cannot read " + f.string());
  Image16 img(m.cols, m.rows);
  for (int y = 0; y < m.rows; ++y)
    for (int x = 0; x < m.cols; ++x) img.at(x, y) = uint16_t(m.at<uint8_t>(y, x)) * 4 + 2;
  return img;
}
}  // namespace

TEST(DiagRealPair, AcquireOnSnapshots) {
  const char* d = std::getenv("DIAG_DIR");
  const fs::path dir = d ? fs::path(d) : fs::path("/src/.diag");
  if (!fs::exists(dir / "calib.json")) GTEST_SKIP();
  setenv("DIAG_PRIOR", "1", 1);
  const Config cfg = load_config(dir / "scanner.json");
  const CalibFile calib = load_calib(dir / "calib.json");
  TrackParams p = track_params_from(cfg.turntable);
  p.max_rms_px = std::max(p.max_rms_px, 3.0);   // as TurntableCalibrator does
  p.solve.reject_px = std::max(p.solve.reject_px, 3.0);
  p.solve.huber_px = std::max(p.solve.huber_px, 1.0);
  const DotTable table = nominal_table(geometry_from(cfg.turntable));
  std::printf("min_contrast %.1f  ring_radius %.1f  min_dots %d\n", p.dot.min_contrast, cfg.turntable.ring_radius_mm, p.min_dots);
  for (const char* tag : {"off10000", "now8000"})
    for (int c = 0; c < 2; ++c) {
      const Image16 im = load_png(dir / (std::string(tag) + "_cam" + std::to_string(c) + ".png"));
      std::ofstream f(dir / (std::string("blobs_") + tag + "_cam" + std::to_string(c) + ".csv"));
      for (const DotObs& o : detect_all(im, p.dot)) f << o.u << "," << o.v << "," << o.area << "," << o.contrast << "," << o.elong << "\n";
    }
  for (const char* tag : {"off10000", "now8000"})
    for (double mc : {4.0})
      for (double gate : {18.0}) {
        std::fprintf(stderr, "==== %s\n", tag);
        TrackParams q = p;
        q.dot.min_contrast = mc;
        q.acquire_gate_px = gate;
        TurntableTracker tr(calib.model, table, Rigid{}, q);
        const Image16 a = load_png(dir / (std::string(tag) + "_cam0.png")), b = load_png(dir / (std::string(tag) + "_cam1.png"));
        const Rigid pred = tr.predict(0);
        const CamObs o0 = tr.observe(0, a, pred, true), o1 = tr.observe(1, b, pred, true);
        const PoseEstimate e = tr.update(0, pred, true, o0, o1);
        const auto i = tr.acquire_info();
        std::printf("%-9s contrast %.0f gate %2.0f: blobs %3d/%3d pairs %3d ring %3d matched %3d -> %s (rms %.2f px, dots %d+%d)\n", tag, mc, gate,
                    i.blobs0, i.blobs1, i.paired, i.ring, i.matched, e.valid ? "POSE FOUND" : "no pose", e.rms_px, e.n_used[0], e.n_used[1]);
      }
}
