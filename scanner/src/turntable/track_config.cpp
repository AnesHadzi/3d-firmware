#include "turntable/track_config.hpp"
namespace scanner {
TurntableGeometry geometry_from(const TurntableConfig& c) {
  TurntableGeometry g;
  g.n_dots = c.dots; g.index_every = c.index_every; g.ring_radius_mm = c.ring_radius_mm; g.ring_z_mm = c.ring_z_mm;
  g.dot_radius_mm = c.dot_radius_mm; g.index_radius_mm = c.index_radius_mm; g.bevel_deg = c.bevel_deg;
  return g;
}
TrackParams track_params_from(const TurntableConfig& c) {
  TrackParams p;
  p.dot.min_contrast = c.min_contrast;
  p.min_dots = c.min_dots;
  p.motion_margin_px = c.motion_margin_px;
  p.solve.sigma_px = c.sigma_px;
  return p;
}
}  // namespace scanner
