#include "tasks/omniperception/camera_geometry.hpp"
#include <iostream>

int main() try
{
  omniperception::CameraGeometry geometry(YAML::Load(
    "left: {yaw_offset_deg: 60, fov_h_deg: 40, fov_v_deg: 30}\n"
    "right: {yaw_offset_deg: -60, fov_h_deg: 40, fov_v_deg: 30}\n"));
  constexpr double RAD = 3.14159265358979323846 / 180;
  if ((geometry.bearing("left", .5, .5) - Eigen::Vector2d(60 * RAD, 0)).norm() > 1e-12 ||
      (geometry.bearing("right", 0, 1) - Eigen::Vector2d(-40 * RAD, 15 * RAD)).norm() > 1e-12)
    throw std::runtime_error("Camera mounting offset or observation direction changed");
  bool rejected = false;
  try { geometry.bearing("missing", .5, .5); }
  catch (const std::out_of_range &) { rejected = true; }
  if (!rejected) throw std::runtime_error("Unknown camera silently used another camera's geometry");
  rejected = false;
  try { omniperception::CameraGeometry invalid(YAML::Load("left: {yaw_offset_deg: 0, fov_h_deg: 0, fov_v_deg: 30}")); }
  catch (const std::invalid_argument &) { rejected = true; }
  if (!rejected) throw std::runtime_error("Invalid FOV accepted");
  std::cout << "PASS: measured camera offsets, angle signs, unknown camera and invalid FOV\n";
  return 0;
}
catch (const std::exception & error) { std::cerr << error.what() << '\n'; return 1; }
