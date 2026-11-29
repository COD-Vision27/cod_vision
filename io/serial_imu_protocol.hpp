#ifndef IO__SERIAL_IMU_PROTOCOL_HPP
#define IO__SERIAL_IMU_PROTOCOL_HPP

#include <yaml-cpp/yaml.h>
#include <Eigen/Geometry>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <vector>

namespace io
{
// UART44: SP, reserved bytes, pitch@19/roll@23/yaw@27, tail 0D.
// Framing belongs to Gimbal; this decoder only converts validated Euler fields.
class SerialIMUProtocol
{
public:
  explicit SerialIMUProtocol(const YAML::Node & yaml)
  {
    if (!yaml || !yaml["protocol"] || yaml["protocol"].as<std::string>() != "uart44")
      throw std::invalid_argument("serial_imu.protocol must be uart44");
    for (const char * key : {"frame_size", "frame_stride"})
      if (yaml[key] && yaml[key].as<size_t>() != 44)
        throw std::invalid_argument("UART44 requires 44-byte size/stride");
    if ((yaml["header"] && yaml["header"].as<std::vector<int>>() != std::vector<int>{'S', 'P'}) ||
        (yaml["tail"] && yaml["tail"].as<std::vector<int>>() != std::vector<int>{0x0d}) ||
        (yaml["rpy_offsets"] && yaml["rpy_offsets"].as<std::array<size_t, 3>>() != offsets_))
      throw std::invalid_argument("UART44 field layout is fixed");
    if (yaml["float_endian"] && yaml["float_endian"].as<std::string>() != "little")
      throw std::invalid_argument("UART44 uses little-endian float32");
    if (yaml["rpy_signs"]) signs_ = yaml["rpy_signs"].as<std::array<double, 3>>();
    if (yaml["rpy_bias_deg"]) bias_ = yaml["rpy_bias_deg"].as<std::array<double, 3>>();
    if (yaml["max_abs_angle_deg"]) max_angle_ = yaml["max_abs_angle_deg"].as<double>();
    if (yaml["inverse"]) inverse_ = yaml["inverse"].as<bool>();
    auto unit = yaml["angle_unit"] ? yaml["angle_unit"].as<std::string>() : "degrees";
    if (unit != "degrees" && unit != "radians")
      throw std::invalid_argument("angle_unit must be degrees or radians");
    radians_ = unit == "radians";
    if (!std::isfinite(max_angle_) || max_angle_ <= 0)
      throw std::invalid_argument("Invalid UART44 angle limit");
    for (size_t i = 0; i < 3; ++i)
      if (!std::isfinite(signs_[i]) || std::abs(signs_[i]) != 1 || !std::isfinite(bias_[i]))
        throw std::invalid_argument("Invalid UART44 signs/bias");
  }

  bool orientation(const uint8_t * data, size_t size, Eigen::Quaterniond & q) const
  {
    if (size != 44 || data[0] != 'S' || data[1] != 'P' || data[43] != 0x0d) return false;
    std::array<double, 3> angles;
    for (size_t i = 0; i < 3; ++i) {
      uint32_t bits = 0;
      for (size_t j = 0; j < 4; ++j) bits |= uint32_t(data[offsets_[i] + j]) << (8 * j);
      float value;
      static_assert(sizeof(value) == sizeof(bits), "Requires 32-bit float");
      std::memcpy(&value, &bits, sizeof(value));
      double degrees = radians_ ? double(value) * 180 / PI : double(value);
      if (!std::isfinite(degrees) || std::abs(degrees) > max_angle_) return false;
      angles[i] = std::remainder(signs_[i] * degrees + bias_[i], 360.0) * PI / 180;
    }
    q = Eigen::AngleAxisd(angles[2], Eigen::Vector3d::UnitZ()) *
        Eigen::AngleAxisd(angles[1], Eigen::Vector3d::UnitY()) *
        Eigen::AngleAxisd(angles[0], Eigen::Vector3d::UnitX());
    q.normalize();
    if (inverse_) q = q.conjugate();
    return true;
  }

private:
  static constexpr double PI = 3.14159265358979323846;
  const std::array<size_t, 3> offsets_{23, 19, 27};
  std::array<double, 3> signs_{1, 1, 1}, bias_{0, 0, 0};
  double max_angle_ = 36000;
  bool radians_ = false, inverse_ = false;
};
}  // namespace io
#endif
