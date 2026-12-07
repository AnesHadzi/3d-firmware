#include "calib/synthetic.hpp"
#include <algorithm>
#include <cmath>
#include <mutex>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>
#include "calib/board_internal.hpp"
namespace scanner {
namespace {
constexpr double kRenderPxPerMm = 10.0;  // board raster resolution (>= 8 px/mm)
constexpr uint8_t kBlack = 20, kWhite = 230;

// Normalized undistorted coordinates of every output pixel. Depends only on the camera, so the last one is cached
// (calibration tests render dozens of poses with the same camera).
struct UndistCache {
  std::mutex mu;
  cv::Matx33d K;
  std::vector<double> dist;
  cv::Size size;
  cv::Mat xy;  // CV_64FC2, size.height x size.width
};
UndistCache& cache() { static UndistCache c; return c; }

cv::Mat normalized_grid(const CameraModel& cam) {
  auto& c = cache();
  std::lock_guard<std::mutex> lock(c.mu);
  if (!c.xy.empty() && c.size == cam.size && c.dist == cam.dist && cv::norm(c.K - cam.K) == 0) return c.xy;
  cv::Mat px(1, cam.size.area(), CV_64FC2);
  auto* p = px.ptr<cv::Vec2d>(0);
  for (int y = 0; y < cam.size.height; ++y)
    for (int x = 0; x < cam.size.width; ++x) p[size_t(y) * cam.size.width + x] = cv::Vec2d(x, y);
  cv::Mat out;
  cv::undistortPoints(px, out, cv::Mat(cam.K), cv::Mat(cam.dist), cv::noArray(), cv::noArray(),
                      cv::TermCriteria(cv::TermCriteria::COUNT | cv::TermCriteria::EPS, 30, 1e-12));
  c.xy = out.reshape(2, cam.size.height).clone();
  c.K = cam.K; c.dist = cam.dist; c.size = cam.size;
  return c.xy;
}
}  // namespace

cv::Mat render_charuco(const BoardConfig& board, const CameraModel& cam, const cv::Vec3d& rvec, const cv::Vec3d& tvec,
                       double noise_sigma, uint64_t seed) {
  // Board raster: OpenCV board (square_x_mm in both directions), white margin of half a square.
  const auto cvboard = make_cv_board(board);
  const int spx = std::max(1, int(std::lround(board.square_x_mm * kRenderPxPerMm)));
  const double ppm = spx / board.square_x_mm;  // raster px per OpenCV-board mm
  const int margin = spx / 2;
  cv::Mat raw;
  cvboard.generateImage(cv::Size(board.cols * spx, board.rows * spx), raw, 0, 1);
  cv::Mat canvas(raw.rows + 2 * margin, raw.cols + 2 * margin, CV_8U, cv::Scalar(255));
  raw.copyTo(canvas(cv::Rect(margin, margin, raw.cols, raw.rows)));

  // Prefilter against aliasing: raster px per camera px at the board center.
  cv::Matx33d Rb;
  cv::Rodrigues(rvec, Rb);
  const double cx_mm = 0.5 * board.cols * board.square_x_mm, cy_mm = 0.5 * board.rows * board.square_y_mm;
  const cv::Vec3d center = Rb * cv::Vec3d(cx_mm, cy_mm, 0) + tvec;
  const double scale = ppm * std::max(center[2], 1.0) / cam.K(0, 0);
  if (scale > 1.0) cv::GaussianBlur(canvas, canvas, cv::Size(0, 0), 0.5 * scale);
  canvas.convertTo(canvas, CV_8U, (kWhite - kBlack) / 255.0, kBlack);

  // Inverse of the plane homography: normalized (x, y, 1) ~ [r1 r2 t] (X, Y, 1).
  const cv::Matx33d M(Rb(0, 0), Rb(0, 1), tvec[0], Rb(1, 0), Rb(1, 1), tvec[1], Rb(2, 0), Rb(2, 1), tvec[2]);
  const cv::Matx33d Mi = M.inv();
  const double ystretch = board.square_x_mm / board.square_y_mm;  // board mm (y) -> OpenCV board mm
  const cv::Mat xy = normalized_grid(cam);
  cv::Mat mapx(cam.size, CV_32F), mapy(cam.size, CV_32F);
  for (int v = 0; v < cam.size.height; ++v) {
    const auto* src = xy.ptr<cv::Vec2d>(v);
    auto* mx = mapx.ptr<float>(v);
    auto* my = mapy.ptr<float>(v);
    for (int u = 0; u < cam.size.width; ++u) {
      const double x = src[u][0], y = src[u][1];
      const double p0 = Mi(0, 0) * x + Mi(0, 1) * y + Mi(0, 2);
      const double p1 = Mi(1, 0) * x + Mi(1, 1) * y + Mi(1, 2);
      const double p2 = Mi(2, 0) * x + Mi(2, 1) * y + Mi(2, 2);
      if (p2 <= 1e-12) { mx[u] = my[u] = -1e6f; continue; }  // plane behind the camera
      const double X = p0 / p2, Y = p1 / p2 * ystretch;
      mx[u] = float(X * ppm + margin - 0.5);
      my[u] = float(Y * ppm + margin - 0.5);
    }
  }
  cv::Mat out;
  cv::remap(canvas, out, mapx, mapy, cv::INTER_LINEAR, cv::BORDER_CONSTANT, cv::Scalar(0));
  if (noise_sigma > 0) {
    cv::Mat f, n(out.size(), CV_32F);
    out.convertTo(f, CV_32F);
    cv::RNG rng(seed);
    rng.fill(n, cv::RNG::NORMAL, 0.0, noise_sigma);
    f += n;
    f.convertTo(out, CV_8U);  // saturating
  }
  return out;
}
}  // namespace scanner
