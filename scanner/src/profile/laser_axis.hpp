#pragma once
#include <cstdint>
#include <deque>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>
#include "geometry/ply.hpp"
namespace scanner {
// The swept laser. Its light is a flat sheet that the servo turns around one fixed axis, so in the rig frame a single angle t gives the
// sheet of every picture: N(t).X = D(t), N(t) = sin(lean) d + cos(lean) (cos t e1 + sin t e2), D(t) = N(t).a + c, with e1, e2 made from d.
struct LaserAxis {
  cv::Vec3d d{1, 0, 0};   // direction of the axis
  double lean = 0;        // rad: the sheet against the axis (0: the axis lies along the sheet)
  cv::Vec3d a{0, 0, 0};   // a point on the axis (at right angles to d)
  double c = 0;           // mm: the sheet beside the axis
  double t_mid = 0;       // rad: middle of the learned sweep
  double t_span = 0;      // rad: its width
  double err_median_mm = 0, err_p95_mm = 0; int planes = 0;   // how well the pictures it was learned from fit
};
// The angle of the sheet the points lie on, robust to the points off it. nullopt: fewer than 12 points or nothing clear.
std::optional<double> sheet_angle(const LaserAxis& ax, const std::vector<ProfilePoint>& pts);
double sheet_distance(const LaserAxis& ax, double t, const cv::Vec3d& X);

// The plane of one picture's points, as four points that span it. Only a line that bends in the picture (or goes over a step) has one.
struct SheetPlane { std::array<cv::Vec3d, 4> p; cv::Vec3d n; };
std::optional<SheetPlane> own_plane(const std::vector<ProfilePoint>& pts);
// nullopt: too few planes, a sweep too narrow to tell the axis, or planes that do not turn around one axis.
std::optional<LaserAxis> fit_laser_axis(const std::vector<SheetPlane>& planes);

// Learns the axis from the pictures of a scan, and drops matches of the two cameras that are off the laser's sheet (a reflection seen by
// both cameras lands there). The axis is used only while the pictures agree with it: after a bump or a new calibration it is learned again.
class LaserSheet {
public:
  explicit LaserSheet(double reject_mm) : reject_mm_(reject_mm) {}
  void load(const std::filesystem::path& file, const std::string& calib_created);   // a missing, broken or other calibration's file: no axis yet
  // Points of one picture in the rig frame: drops those further than reject_mm from the sheet and lowers the weight of the rest with
  // the distance. Returns how many were dropped.
  int check(std::vector<ProfilePoint>& pts);
  void learn(const std::vector<ProfilePoint>& pts);   // the same picture after drop_stray and trim_line_ends
  // After a station: fits the axis if there is none, or fits it again when it was learned in this scan (more pictures). True: axis_ is new.
  bool fit();
  void save(const std::filesystem::path& file, const std::string& calib_created) const;
  const std::optional<LaserAxis>& axis() const { return axis_; }
  bool trusted() const;
private:
  double reject_mm_;
  std::optional<LaserAxis> axis_;
  bool learned_here_ = false;
  std::deque<char> agree_;   // the last pictures: did most points lie on the sheet
  std::vector<SheetPlane> planes_;
  uint32_t stride_ = 1, seen_ = 0;
};
}
