#include "turntable/synthetic_dots.hpp"
#include <algorithm>
#include <cmath>
#include <opencv2/imgproc.hpp>
namespace scanner {
Image16 render_dots(const CameraModel& cam, const Rigid& T, const DotTable& table, const DotRender& r) {
  const int W = cam.size.width, H = cam.size.height;
  cv::Mat canvas(H, W, CV_32F, cv::Scalar(r.black));
  std::vector<cv::Vec3d> rim;
  for (const TableDot& d : table.dots) {
    const cv::Vec3d Xc = T * d.X, nc = T.R * d.n;
    if (-nc.dot(Xc) / cv::norm(Xc) < 0.05) continue;
    dot_rim(d, 32, rim);
    std::vector<cv::Vec2d> pts;
    bool ok = true;
    for (const auto& X : rim) {
      cv::Vec2d q;
      if (!project_pixel(cam, T * X, q)) { ok = false; break; }
      pts.push_back(q);
    }
    if (!ok) continue;
    double xa = 1e9, xb = -1e9, ya = 1e9, yb = -1e9;
    for (const auto& q : pts) { xa = std::min(xa, q[0]); xb = std::max(xb, q[0]); ya = std::min(ya, q[1]); yb = std::max(yb, q[1]); }
    const int x0 = int(std::floor(xa)) - 1, y0 = int(std::floor(ya)) - 1, x1 = int(std::ceil(xb)) + 2, y1 = int(std::ceil(yb)) + 2;
    if (x0 < 0 || y0 < 0 || x1 > W || y1 > H) continue;
    constexpr int SS = 4;
    cv::Mat hi((y1 - y0) * SS, (x1 - x0) * SS, CV_8U, cv::Scalar(0));
    std::vector<cv::Point> poly;
    for (const auto& q : pts)   // pixel centers sit at integer coordinates, also in the supersampled mask
      poly.emplace_back(int(std::lround(((q[0] - x0 + 0.5) * SS - 0.5) * 16)), int(std::lround(((q[1] - y0 + 0.5) * SS - 0.5) * 16)));
    cv::fillConvexPoly(hi, poly, cv::Scalar(255), cv::LINE_8, 4);
    cv::Mat cov;
    cv::resize(hi, cov, cv::Size(x1 - x0, y1 - y0), 0, 0, cv::INTER_AREA);
    cv::Mat roi = canvas(cv::Rect(x0, y0, x1 - x0, y1 - y0));
    cv::Mat add;
    cov.convertTo(add, CV_32F, r.dot_level / 255.0);
    roi += add;
  }
  if (r.blur_px > 0) cv::GaussianBlur(canvas, canvas, cv::Size(0, 0), r.blur_px);
  if (r.noise > 0) {
    cv::RNG rng(r.seed);
    cv::Mat n(H, W, CV_32F);
    rng.fill(n, cv::RNG::NORMAL, 0, r.noise);
    canvas += n;
  }
  Image16 img(W, H);
  for (int y = 0; y < H; ++y) {
    const float* row = canvas.ptr<float>(y);
    for (int x = 0; x < W; ++x) img.data[size_t(y) * W + x] = uint16_t(std::clamp(std::lround(row[x]), 0L, 1023L));
  }
  return img;
}
}  // namespace scanner
