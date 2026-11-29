#ifndef IO__GIMBAL_HPP
#define IO__GIMBAL_HPP

#include <Eigen/Geometry>
#include <array>
#include <atomic>
#include <chrono>
#include <mutex>
#include <memory>
#include <string>
#include <thread>
#include <tuple>

#include "serial/serial.h"
#include "state.hpp"
#include "io/serial_imu_protocol.hpp"
#include "io/serial_command_protocol.hpp"
#include "tools/thread_safe_queue.hpp"

namespace io
{
struct __attribute__((packed)) GimbalToVision
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t mode;  // 0: 空闲, 1: 自瞄, 2: 小符, 3: 大符
  float q[4];    // wxyz顺序
  float yaw;
  float yaw_vel;
  float pitch;
  float pitch_vel;
  float bullet_speed;
  uint16_t bullet_count;  // 子弹累计发送次数
  uint16_t crc16;  // 保留字段，接收时不校验。
  uint8_t tail = 0x0d;
};

static_assert(sizeof(GimbalToVision) == 44);

// 用户电控 MiniPC_Transmit_Info 的 UART 布局；q 区域为保留零字节，不能当四元数。
struct __attribute__((packed)) UARTGimbalToVision
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t reserved_mode = 0;
  uint8_t reserved_q[16]{};
  float pitch, roll, yaw, pitch_vel, yaw_vel;
  uint16_t reserved_count = 0, crc16 = 0;
  uint8_t tail = 0x0d;
};

static_assert(sizeof(UARTGimbalToVision) == 44);

struct __attribute__((packed)) VisionToGimbal
{
  uint8_t head[2] = {'S', 'P'};
  uint8_t mode;  // 0: 不控制, 1: 控制云台但不开火，2: 控制云台且开火
  float yaw;
  float yaw_vel;
  float yaw_acc;
  float pitch;
  float pitch_vel;
  float pitch_acc;
  uint8_t reserved[14]{};  // 原SP轨迹接口保留区；UART发送由编码器转成原44字节欧拉角顺序，忽略acc。
  uint16_t crc16 = 0;  // 通信测试固定发送 0。
  uint8_t tail = 0x0d;
};

static_assert(sizeof(VisionToGimbal) == 44);

struct GimbalCommunicationStats
{
  uint64_t rx_bytes = 0, rx_frames = 0, rx_discarded_bytes = 0, rx_bad_tails = 0;
  uint64_t tx_attempts = 0, tx_frames = 0, tx_bytes = 0, tx_errors = 0;
  double rx_interval_mean_ms = 0, rx_interval_m2 = 0, rx_interval_max_ms = 0;
  double rx_parse_mean_ms = 0, rx_parse_max_ms = 0;
  double tx_write_mean_ms = 0, tx_write_m2 = 0, tx_write_max_ms = 0;
  std::chrono::steady_clock::time_point last_rx{};
};

/**
 * @brief 无串口依赖的独立 44 字节下行控制帧纯编码函数。
 *
 * 根据 YAML 中的 `gimbal_protocol`（`uart44` 或 `quaternion44`）与单位配置，
 * 将规划器输出的弧度制角度、角速度、角加速度及控制/开火标志打包为与物理串口完全一致的
 * 44 字节二进制帧（`SP` 帧头 + payload + `0x0D` 帧尾）。
 * 即使未连接真实云台串口（未构造 `io::Gimbal`），上层可视化调试程序也可调用本函数预览真实待发帧。
 */
std::array<uint8_t, sizeof(VisionToGimbal)> encode_vision_to_gimbal_frame(
  const YAML::Node & yaml, bool control, bool fire, float yaw, float yaw_vel, float yaw_acc,
  float pitch, float pitch_vel, float pitch_acc);

class Gimbal
{
public:
  Gimbal(const std::string & config_path, bool wait_for_rx = true);

  ~Gimbal();

  GimbalMode mode() const;
  GimbalState state() const;
  GimbalCommunicationStats communication_stats() const;
  std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point> latest_pose() const;
  /// 线程安全读取最近一帧校验通过的 44 字节上行原始串口帧（供串口诊断 hex 预览）。
  std::array<uint8_t, sizeof(GimbalToVision)> latest_rx_frame() const;
  /// 线程安全读取最近一次下发编码生成的 44 字节下行原始串口帧。
  std::array<uint8_t, sizeof(VisionToGimbal)> latest_tx_frame() const;
  size_t tx_frame_size() const
  { return sizeof(VisionToGimbal); }
  bool is_uart() const { return uart_mode_; }
  std::string str(GimbalMode mode) const;
  Eigen::Quaterniond q(std::chrono::steady_clock::time_point t);

  void send(
    bool control, bool fire, float yaw, float yaw_vel, float yaw_acc, float pitch, float pitch_vel,
    float pitch_acc);

  void send(io::VisionToGimbal VisionToGimbal);

private:
  serial::Serial serial_;

  std::thread thread_;
  std::atomic<bool> quit_ = false;
  mutable std::mutex mutex_;

  GimbalToVision rx_data_;
  VisionToGimbal tx_data_;
  std::array<uint8_t, sizeof(GimbalToVision)> last_rx_frame_{};
  std::array<uint8_t, sizeof(VisionToGimbal)> last_tx_frame_{};

  GimbalMode mode_ = GimbalMode::IDLE;
  GimbalState state_{};
  GimbalCommunicationStats communication_stats_{};
  Eigen::Quaterniond latest_q_{Eigen::Quaterniond::Identity()};
  std::chrono::steady_clock::time_point latest_pose_time_{};
  int imu_wait_ms_ = 100, imu_max_age_ms_ = 200;
  tools::ThreadSafeQueue<std::tuple<Eigen::Quaterniond, std::chrono::steady_clock::time_point>, true>
    queue_{1000};
  bool uart_mode_ = false;
  double uart_angle_scale_ = 1, uart_velocity_scale_ = 1;
  std::unique_ptr<SerialIMUProtocol> uart_rx_protocol_;
  std::unique_ptr<SerialCommandProtocol> uart_tx_protocol_;
  GimbalMode uart_mode_value_ = GimbalMode::AUTO_AIM;
  double uart_bullet_speed_ = 22;

  void read_thread();
  void write_command(const uint8_t * data = nullptr, size_t size = sizeof(VisionToGimbal));
  void reconnect();
  static GimbalMode parse_uart_mode(const YAML::Node & yaml);
};

}  // namespace io

#endif  // IO__GIMBAL_HPP
