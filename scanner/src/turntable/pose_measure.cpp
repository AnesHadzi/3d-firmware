#include "turntable/pose_measure.hpp"
#include <algorithm>
#include <cmath>
#include <fstream>
namespace scanner {
namespace {
constexpr double kDeg = 180.0 / CV_PI;
double median(std::vector<double> v) {
  if (v.empty()) return 0;
  const size_t m = v.size() / 2;
  std::nth_element(v.begin(), v.begin() + std::ptrdiff_t(m), v.end());
  const double hi = v[m];
  if (v.size() % 2) return hi;
  return 0.5 * (hi + *std::max_element(v.begin(), v.begin() + std::ptrdiff_t(m)));
}
double angle_deg(const Rigid& a, const Rigid& b) { return cv::norm(rot_log(a.R.t() * b.R)) * kDeg; }
}  // namespace

Rigid median_pose(const std::vector<Rigid>& poses) {
  if (poses.empty()) return Rigid{};
  const cv::Matx33d R0 = poses.front().R;
  std::vector<double> w[3], t[3];
  for (const Rigid& p : poses) {
    const cv::Vec3d r = rot_log(R0.t() * p.R);
    for (int k = 0; k < 3; ++k) { w[k].push_back(r[k]); t[k].push_back(p.t[k]); }
  }
  return Rigid{R0 * rot_exp(cv::Vec3d(median(w[0]), median(w[1]), median(w[2]))), cv::Vec3d(median(t[0]), median(t[1]), median(t[2]))};
}

PoseNoise pose_noise(const Rigid& axis_from_rig, const std::vector<Rigid>& poses) {
  PoseNoise out;
  out.n = int(poses.size());
  if (poses.empty()) return out;
  std::vector<AxisPose> a;
  for (const Rigid& p : poses) a.push_back(axis_pose(axis_from_rig, p));
  auto turn = [&](const AxisPose& x) { return std::remainder(x.theta_deg - a.front().theta_deg, 360.0); };
  double mt = 0, mx = 0, my = 0;
  cv::Vec3d ms(0, 0, 0);
  for (const AxisPose& x : a) { mt += turn(x); mx += x.tilt_x_deg; my += x.tilt_y_deg; ms += x.shift_mm; }
  const double k = 1.0 / double(a.size());
  mt *= k; mx *= k; my *= k; ms *= k;
  double st = 0, sl = 0, ss = 0;
  for (const AxisPose& x : a) {
    const cv::Vec3d d = x.shift_mm - ms;
    st += (turn(x) - mt) * (turn(x) - mt);
    sl += (x.tilt_x_deg - mx) * (x.tilt_x_deg - mx) + (x.tilt_y_deg - my) * (x.tilt_y_deg - my);
    ss += d.dot(d);
  }
  out.turn_deg = std::sqrt(st * k);
  out.tilt_deg = std::sqrt(sl * k);
  out.shift_mm = std::sqrt(ss * k);
  return out;
}

nlohmann::json pose_to_json(const PoseMeasurement& m) {
  using nlohmann::json;
  json R = json::array();
  for (int i = 0; i < 3; ++i) for (int j = 0; j < 3; ++j) R.push_back(m.pose.R(i, j));
  return {{"ok", m.ok}, {"frames", m.frames},
          {"turn_deg", m.axis.theta_deg}, {"tilt_deg", m.axis.tilt_deg}, {"tilt_x_deg", m.axis.tilt_x_deg}, {"tilt_y_deg", m.axis.tilt_y_deg},
          {"shift_mm", {m.axis.shift_mm[0], m.axis.shift_mm[1], m.axis.shift_mm[2]}},
          {"rig_from_turntable", {{"R", R}, {"t", {m.pose.t[0], m.pose.t[1], m.pose.t[2]}}}},
          {"drift_deg", m.drift_deg}, {"drift_mm", m.drift_mm}, {"spread_deg", m.spread_deg}, {"spread_mm", m.spread_mm},
          {"rms_px", m.rms_px}, {"dots", {m.dots[0], m.dots[1]}}, {"dot_count", m.dot_count}, {"arc_deg", m.arc_deg},
          {"cam1_turn_deg", {m.cam1_turn[0] * kDeg, m.cam1_turn[1] * kDeg, m.cam1_turn[2] * kDeg}}};
}

std::optional<Rigid> pose_from_json(const nlohmann::json& j) {
  try {
    if (!j.value("ok", false)) return std::nullopt;
    const auto& r = j.at("rig_from_turntable");
    const auto& R = r.at("R");
    const auto& t = r.at("t");
    if (R.size() != 9 || t.size() != 3) return std::nullopt;
    Rigid p;
    for (int i = 0; i < 9; ++i) p.R(i / 3, i % 3) = R.at(size_t(i)).get<double>();
    for (int i = 0; i < 3; ++i) p.t[i] = t.at(size_t(i)).get<double>();
    return p;
  } catch (const std::exception&) { return std::nullopt; }
}

std::optional<Rigid> read_pose_file(const std::filesystem::path& f) {
  std::ifstream in(f);
  if (!in) return std::nullopt;
  const nlohmann::json j = nlohmann::json::parse(in, nullptr, false);
  if (j.is_discarded()) return std::nullopt;
  return pose_from_json(j);
}

cv::Vec3d cam1_turn_from_json(const nlohmann::json& j) {
  try {
    const auto& a = j.at("cam1_turn_deg");
    return cv::Vec3d(a.at(0).get<double>(), a.at(1).get<double>(), a.at(2).get<double>()) * (1 / kDeg);
  } catch (const std::exception&) { return {0, 0, 0}; }
}

cv::Vec3d read_cam1_turn(const std::filesystem::path& f) {
  std::ifstream in(f);
  const nlohmann::json j = in ? nlohmann::json::parse(in, nullptr, false) : nlohmann::json();
  return j.is_discarded() ? cv::Vec3d(0, 0, 0) : cam1_turn_from_json(j);
}

void write_pose_file(const std::filesystem::path& f, const Rigid& axis_from_rig, const Rigid& rig_from_tt) {
  PoseMeasurement m;
  m.ok = true;
  m.pose = rig_from_tt;
  m.axis = axis_pose(axis_from_rig, rig_from_tt);
  std::ofstream(f) << pose_to_json(m).dump(2) << "\n";
}

PoseMove pose_move(const Rigid& from, const Rigid& to) {
  const Rigid d = from.inverse() * to;   // the new pose in the old turntable frame
  return {cv::norm(rot_log(d.R)) * kDeg, cv::norm(d.t)};
}

PoseChange pose_change(const Rigid& axis_from_rig, const Rigid& before, const Rigid& after) {
  const PoseMove mv = pose_move(before, after);
  const AxisPose a = axis_pose(axis_from_rig, before), b = axis_pose(axis_from_rig, after);
  return {mv.deg, mv.mm, b.tilt_x_deg - a.tilt_x_deg, b.tilt_y_deg - a.tilt_y_deg, std::remainder(b.theta_deg - a.theta_deg, 360.0),
          b.shift_mm[0] - a.shift_mm[0], b.shift_mm[1] - a.shift_mm[1], b.shift_mm[2] - a.shift_mm[2]};
}

void PoseCollector::add(const PoseEstimate& e) {
  if (!e.valid) { win_.clear(); return; }
  if (e.acquired) return;
  win_.push_back(e);
  while (int(win_.size()) > p_.frames) win_.pop_front();
}

PoseMeasurement PoseCollector::state() const {
  PoseMeasurement m;
  m.frames = int(win_.size());
  if (m.frames < 2) return m;
  std::vector<Rigid> all, first, second;
  double rms = 0, d0 = 0, d1 = 0;
  for (int i = 0; i < m.frames; ++i) {
    all.push_back(win_[size_t(i)].pose);
    (i < m.frames / 2 ? first : second).push_back(win_[size_t(i)].pose);
    rms += win_[size_t(i)].rms_px; d0 += win_[size_t(i)].n_used[0]; d1 += win_[size_t(i)].n_used[1];
  }
  m.pose = median_pose(all);
  m.axis = axis_pose(axis_from_rig_, m.pose);
  const Rigid a = median_pose(first), b = median_pose(second);
  m.drift_deg = angle_deg(a, b);
  m.drift_mm = cv::norm(b.t - a.t);
  double sa = 0, st = 0;
  for (const Rigid& p : all) { const double da = angle_deg(m.pose, p), dt = cv::norm(p.t - m.pose.t); sa += da * da; st += dt * dt; }
  m.spread_deg = std::sqrt(sa / m.frames);
  m.spread_mm = std::sqrt(st / m.frames);
  m.rms_px = rms / m.frames;
  m.dots[0] = int(std::lround(d0 / m.frames)); m.dots[1] = int(std::lround(d1 / m.frames));
  std::vector<double> count, arc;
  for (const PoseEstimate& e : win_) { count.push_back(e.dots); arc.push_back(e.arc_deg); }
  m.dot_count = int(std::lround(median(count)));
  m.arc_deg = median(arc);
  m.ok = m.frames >= p_.frames && m.drift_deg <= p_.still_deg && m.drift_mm <= p_.still_mm && m.arc_deg >= p_.min_arc_deg;
  return m;
}
}  // namespace scanner
