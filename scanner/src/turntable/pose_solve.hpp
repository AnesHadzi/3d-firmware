#pragma once
#include <vector>
#include "geometry/camera_model.hpp"
#include "turntable/dot_table.hpp"
#include "turntable/rigid.hpp"
namespace scanner {
// One measured dot: camera, which table dot it is, its pixel.
struct DotMeas { int cam = 0; int idx = 0; double u = 0, v = 0; double ratio = 1; double wv = 1; };   // wv: weight for the view angle (a dot seen at a grazing angle has a less certain center)   // ratio: blob area / predicted dot area (tracking: the label check)

struct SolveParams {
  double sigma_px = 0.15;     // noise of one measured center (sets the weights and the reported uncertainty)
  double huber_px = 0.4;      // residuals above this count linearly, not quadratically
  double reject_px = 1.5;     // after the fit, measurements further off than this are dropped and it is refit
  int max_iter = 10;
  int rim_samples = 8;        // points on a dot's rim used to predict where its blob centroid lands (0 = project the center)
};
struct PoseSolution {
  bool ok = false;
  Rigid pose;                 // rig <- turntable
  double rms_px = 0;          // of the kept measurements
  int n_used[2] = {0, 0};     // kept measurements per camera
  cv::Matx66d cov;            // of (rotation about the turntable origin in the rig frame [rad], translation [mm])
  std::vector<double> resid;  // per input measurement: pixel distance to the fit (-1: no prediction, e.g. behind the camera)
  std::vector<char> kept;
};
// Where a dot's blob lands in camera `cam` for turntable pose T (rig <- turntable). false if it is not in front of the camera.
bool predict_dot_pixel(const StereoModel& m, int cam, const TableDot& d, const Rigid& T, int rim_samples, cv::Vec2d& px);
// Does the dot face the camera (its surface normal points toward it)? cos_min = cosine of the largest view angle.
// Cosine of the angle between the dot's normal and the direction to the camera (<= 0: facing away).
double dot_view_cos(const StereoModel& m, int cam, const TableDot& d, const Rigid& T);
bool dot_faces_camera(const StereoModel& m, int cam, const TableDot& d, const Rigid& T, double cos_min = 0.17);

// Gauss-Newton / Levenberg-Marquardt over the 6 pose parameters, both cameras at once, Huber weights, then a
// rejection pass. Needs >= 4 measurements (3 dots in one camera are not enough to fix a turn about the viewing
// direction of a flat ring, so >= 6 are asked for in the caller).
PoseSolution solve_pose(const StereoModel& m, const DotTable& table, const std::vector<DotMeas>& meas, const Rigid& init,
                        const SolveParams& p);
}  // namespace scanner
