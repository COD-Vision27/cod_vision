#ifndef IO__GIMBAL_STATE_HPP
#define IO__GIMBAL_STATE_HPP
#include <cstdint>

namespace io
{
enum class GimbalMode { IDLE, AUTO_AIM, SMALL_BUFF, BIG_BUFF };

// Algorithm-facing state has no dependency on serial or camera drivers.
struct GimbalState
{
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;
};
}  // namespace io
#endif
