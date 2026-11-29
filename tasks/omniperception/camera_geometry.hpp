#ifndef OMNIPERCEPTION__CAMERA_GEOMETRY_HPP
#define OMNIPERCEPTION__CAMERA_GEOMETRY_HPP

#include <Eigen/Core>
#include <yaml-cpp/yaml.h>
#include <cmath>
#include <map>
#include <stdexcept>
#include <string>

namespace omniperception
{
// Bearing observations only; robot control belongs to Planner and its adapter.
class CameraGeometry
{
public:
  explicit CameraGeometry(const YAML::Node & cameras)
  {
    if (!cameras.IsMap() || cameras.size() == 0)
      throw std::invalid_argument("omni_cameras must contain measured camera views");
    for (const auto & entry : cameras) {
      auto name = entry.first.as<std::string>();
      auto node = entry.second;
      View view{node["yaw_offset_deg"].as<double>(), node["fov_h_deg"].as<double>(),
                node["fov_v_deg"].as<double>()};
      if (!std::isfinite(view.yaw) || !std::isfinite(view.horizontal) ||
          !std::isfinite(view.vertical) || view.horizontal <= 0 || view.horizontal >= 180 ||
          view.vertical <= 0 || view.vertical >= 180)
        throw std::invalid_argument("Invalid camera mounting angle/FOV");
      views_.emplace(name, view);
    }
  }

  Eigen::Vector2d bearing(const std::string & camera, double x, double y) const
  {
    const auto & view = views_.at(camera);
    if (!std::isfinite(x) || !std::isfinite(y))
      throw std::invalid_argument("Non-finite normalized camera observation");
    constexpr double RAD = 3.14159265358979323846 / 180;
    return {(view.yaw + (0.5 - x) * view.horizontal) * RAD,
            ((y - 0.5) * view.vertical) * RAD};
  }

private:
  struct View { double yaw, horizontal, vertical; };
  std::map<std::string, View> views_;
};
}  // namespace omniperception
#endif
