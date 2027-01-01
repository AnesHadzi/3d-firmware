#include <iostream>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include "calib/calib_checks.hpp"
#include "calib/calib_file.hpp"
#include "calib/calib_report.hpp"
#include "calib/calibrate.hpp"
#include "cli/cli_util.hpp"
#include "cli/commands.hpp"
#include "common/errors.hpp"
#include "common/util.hpp"
#include "common/version.hpp"
#include "storage/session.hpp"
namespace fs = std::filesystem;
namespace scanner {
namespace {
// Detected ChArUco corners drawn on the image (sensor orientation), with the view name and corner count.
void write_overlay(const fs::path& file, const cv::Mat& gray, const BoardConfig& board, const std::string& label) {
  const Detection d = detect_charuco(gray, board);
  cv::Mat bgr;
  cv::cvtColor(gray, bgr, cv::COLOR_GRAY2BGR);
  for (size_t i = 0; i < d.corners.size(); ++i) {
    cv::circle(bgr, d.corners[i], 6, {0, 0, 255}, 2, cv::LINE_AA);
    if (i < d.ids.size())
      cv::putText(bgr, std::to_string(d.ids[i]), d.corners[i] + cv::Point2f(7, -7), cv::FONT_HERSHEY_SIMPLEX, 0.5,
                  {0, 255, 255}, 1, cv::LINE_AA);
  }
  cv::putText(bgr, label + ": " + std::to_string(d.corners.size()) + " corners, " + std::to_string(d.markers) + " markers",
              {20, 40}, cv::FONT_HERSHEY_SIMPLEX, 1.0, {0, 255, 0}, 2, cv::LINE_AA);
  cv::imwrite(file.string(), bgr);
}
}  // namespace

int run_calibrate(const Config& cfg, const fs::path& session_dir) {
  const Session session = Session::open(session_dir);
  std::vector<CalibInput> views;
  for (const fs::path& p : session.pairs()) {
    CalibInput in;
    in.name = p.filename().string();
    in.img0 = to_gray8(read_png16(p / "cam0.png"));
    in.img1 = to_gray8(read_png16(p / "cam1.png"));
    views.push_back(std::move(in));
  }
  const fs::path out_dir = fs::path(cfg.capture.calib_dir) / local_time("%Y-%m-%d_%H%M%S");
  fs::create_directories(out_dir);
  const std::string header = "session: " + session.dir().string() + "\ncalibration pairs: " + std::to_string(views.size()) + "\n\n";
  for (const CalibInput& v : views) {
    write_overlay(out_dir / ("overlay_" + v.name + "_cam0.png"), v.img0, cfg.board, v.name + " cam0");
    write_overlay(out_dir / ("overlay_" + v.name + "_cam1.png"), v.img1, cfg.board, v.name + " cam1");
  }
  const fs::path report = out_dir / "calib_report.txt";
  if (views.empty()) {
    write_file(report, header + "ERROR: no *_calib_* pairs in the session\n");
    write_file(out_dir / "calib_report.json", calib_report_json(CalibResult{}, "no calibration pairs in the session").dump() + "\n");
    std::cerr << "scanner: calibrate: no *_calib_* pairs in " << session.dir().string() << " (report: " << report.string() << ")\n";
    return kExitCalib;
  }
  CalibResult partial;
  CalibResult r;
  try {
    r = calibrate_stereo(views, cfg.board, cfg.limits, &partial);
  } catch (const CalibError& e) {
    write_file(report, header + format_report(partial) + "\nERROR: " + e.what() + "\n");
    write_file(out_dir / "calib_report.json", calib_report_json(partial, e.what()).dump() + "\n");
    std::cout << format_report(partial);
    std::cerr << "scanner: calibrate failed: " << e.what() << " (report: " << report.string() << ")\n";
    return kExitCalib;
  }
  CalibFile c;
  c.created = local_time("%Y-%m-%dT%H:%M:%S%z");
  c.software_version = SCANNER_VERSION;
  c.board = cfg.board;
  c.model = r.model;
  c.rms0 = r.rms0;
  c.rms1 = r.rms1;
  c.rms_stereo = r.rms_stereo;
  c.baseline_mm = r.baseline_mm;
  c.axis_angle_deg = r.axis_angle_deg;
  const fs::path cf = calib_file(cfg);
  save_board_numbers(cfg.capture.calib_dir, c, r.used);
  save_calib(cf, c);
  write_file(report, header + format_report(r) + "\ncalib.json: " + cf.string() + "\n");
  write_file(out_dir / "calib_report.json", calib_report_json(r, "").dump() + "\n");
  std::cout << format_report(r);
  std::cout << "wrote " << cf.string() << " (report and overlays in " << out_dir.string() << ")\n";
  std::cout << "next: the turntable calibration ('scanner turntable-calib'): the one before belongs to the old camera calibration\n";
  return kExitOk;
}
}  // namespace scanner
