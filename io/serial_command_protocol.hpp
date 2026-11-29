#ifndef IO__SERIAL_COMMAND_PROTOCOL_HPP
#define IO__SERIAL_COMMAND_PROTOCOL_HPP

#include <yaml-cpp/yaml.h>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace io
{
// SP44 Euler output: fixed offsets, reserved/CRC bytes zero, no acceleration fields.
class SerialCommandProtocol
{
public:
  explicit SerialCommandProtocol(const YAML::Node & yaml)
  {
    if (!yaml || !yaml["protocol"] || yaml["protocol"].as<std::string>() != "sp44")
      throw std::invalid_argument("UART44 requires serial_imu.tx.protocol: sp44");
    if ((yaml["header"] && yaml["header"].as<std::vector<int>>() != std::vector<int>{'S', 'P'}) ||
        (yaml["tail"] && yaml["tail"].as<std::vector<int>>() != std::vector<int>{0x0d}))
      throw std::invalid_argument("SP44 command markers are fixed");
    auto unit = yaml["angle_unit"] ? yaml["angle_unit"].as<std::string>() : "degrees";
    if (unit != "degrees" && unit != "radians")
      throw std::invalid_argument("UART TX angle_unit must be degrees or radians");
    degrees_ = unit == "degrees";
  }

  std::array<uint8_t, 44> encode(
    bool control, bool fire, double yaw, double yaw_vel, double pitch, double pitch_vel) const
  {
    const double scale = degrees_ ? 180.0 / 3.14159265358979323846 : 1.0;
    std::array<uint8_t, 44> frame{};
    frame[0] = 'S'; frame[1] = 'P';
    frame[2] = control ? (fire ? 2 : 1) : 0;
    put_float(frame, 19, pitch * scale);
    put_float(frame, 27, yaw * scale);
    put_float(frame, 31, pitch_vel * scale);
    put_float(frame, 35, yaw_vel * scale);
    frame[43] = 0x0d;
    return frame;
  }

private:
  bool degrees_ = true;
  static void put_float(std::array<uint8_t, 44> & frame, size_t offset, double value)
  {
    if (!std::isfinite(value) || std::abs(value) > std::numeric_limits<float>::max())
      throw std::invalid_argument("UART command cannot be represented as finite float32");
    float number = static_cast<float>(value);
    uint32_t bits;
    static_assert(sizeof(number) == sizeof(bits), "Requires 32-bit float");
    std::memcpy(&bits, &number, sizeof(bits));
    for (size_t i = 0; i < 4; ++i) frame[offset + i] = (bits >> (8 * i)) & 0xff;
  }
};
}  // namespace io
#endif
