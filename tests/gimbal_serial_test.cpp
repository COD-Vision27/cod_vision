/**
 * @file gimbal_serial_test.cpp
 * @brief 云台/IMU 44字节串口通信专用诊断与 PTY 回环自测工具。
 *
 * 【设计边界与安全准则】
 * 1. 默认安全只读（READ-ONLY）：不带发送参数启动时，底层以 `wait_for_rx=false` 打开串口，
 *    保证 `tx_attempts == 0` 零字节下发，周期性打印姿态四元数、欧拉角（deg/rad）、角速度、
 *    接收帧率（Hz）、错尾计数（bad_tails）、丢弃噪声字节（discarded）及最新 44B 原始帧十六进制预览。
 * 2. 显式受控下发（强制禁开火）：
 *    - `--send-zero`：周期发送 `control=false, fire=false` 全零安全帧，检验下行链路写耗时与稳定性；
 *    - `--send-angles`：将命令行角度/角速度由度转为弧度，以 `control=true, fire=false` 下发定点测试帧，
 *      并在程序收到退出信号（Ctrl+C 或定时结束）前自动补发全零停控帧释放云台。
 * 3. 无硬件回环自测（`--self-test`）：基于 Linux `openpty()` 创建主从虚拟串口，在单机无电控条件下
 *    完整回归验证 `uart44` 与 `quaternion44` 双协议编解码、噪声重同步、错尾统计及缺口诊断逻辑。
 * 4. 缺失串口友好诊断：当配置的串口路径不存在或权限不足时，自动枚举 `/dev/serial/by-id/*`、
 *    `/dev/ttyACM*`、`/dev/ttyUSB*` 候选设备并输出四步排障指引，以退出码 `2` 优雅返回。
 */

#include "io/gimbal/gimbal.hpp"

#include <fcntl.h>
#include <fmt/core.h>
#include <poll.h>
#include <pty.h>
#include <termios.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

using namespace std::chrono_literals;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;

struct Options
{
  std::string config_path = "configs/standard3.yaml";
  std::string port_override;
  double report_ms = 500.0;
  double interval_ms = 10.0;
  double duration_s = 0.0;
  bool send_zero = false;
  bool send_angles = false;
  double yaw_deg = 0.0;
  double pitch_deg = 0.0;
  double yaw_vel_deg = 0.0;
  double pitch_vel_deg = 0.0;
  bool check_live = false;
  bool self_test = false;
  bool help = false;
};

void print_usage(const char * prog)
{
  std::cout
    << "Usage: " << prog << " [<config-path=configs/standard3.yaml>] [options]\n\n"
    << "Dedicated gimbal serial diagnostic & loopback test utility.\n"
    << "Default mode is strictly READ-ONLY (never calls gimbal.send, tx_attempts == 0).\n\n"
    << "Options:\n"
    << "  -h, --help                 Show this help message and exit\n"
    << "  --port=<device>            Override serial port path in YAML config\n"
    << "  --report-ms=<ms>           Status report period in milliseconds (default: 500)\n"
    << "  --duration=<seconds>       Run duration in seconds (0 = until Ctrl+C, default: 0)\n"
    << "  --interval-ms=<ms>         TX period in milliseconds when sending (default: 10)\n"
    << "  --check-live               Run 1.5s read-only live hardware communication gate and exit\n"
    << "  --send-zero                Send safe zero frame (control=false, fire=false)\n"
    << "  --send-angles              Send angle command (control=true, fire=false)\n"
    << "  --yaw-deg=<deg>            Target yaw in degrees for --send-angles (default: 0)\n"
    << "  --pitch-deg=<deg>          Target pitch in degrees for --send-angles (default: 0)\n"
    << "  --yaw-vel-deg=<deg/s>      Target yaw velocity in deg/s (default: 0)\n"
    << "  --pitch-vel-deg=<deg/s>    Target pitch velocity in deg/s (default: 0)\n"
    << "  --self-test                Run built-in Linux PTY loopback self-test and exit\n";
}

bool parse_double_arg(const std::string & val, const std::string & name, double & out)
{
  try {
    size_t idx = 0;
    out = std::stod(val, &idx);
    if (idx != val.size() || !std::isfinite(out)) {
      throw std::invalid_argument("non-finite");
    }
    return true;
  } catch (...) {
    tools::logger()->error("[gimbal_serial_test] Invalid numeric value for {}: '{}'", name, val);
    return false;
  }
}

bool parse_cli(int argc, char * argv[], Options & opts)
{
  bool positional_set = false;
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "-h" || arg == "--help" || arg == "-?" || arg == "--usage") {
      opts.help = true;
      return true;
    }
    if (arg == "--self-test") {
      opts.self_test = true;
      continue;
    }
    if (arg == "--check-live") {
      opts.check_live = true;
      continue;
    }
    if (arg == "--send-zero") {
      opts.send_zero = true;
      continue;
    }
    if (arg == "--send-angles") {
      opts.send_angles = true;
      continue;
    }

    auto consume_value = [&](const std::string & prefix, std::string & value_out) -> bool {
      if (arg.rfind(prefix + "=", 0) == 0) {
        value_out = arg.substr(prefix.size() + 1);
        return true;
      }
      if (arg == prefix) {
        if (i + 1 >= argc) {
          tools::logger()->error("[gimbal_serial_test] Missing value after {}", prefix);
          throw std::invalid_argument("missing value");
        }
        value_out = argv[++i];
        return true;
      }
      return false;
    };

    std::string val;
    try {
      if (consume_value("--port", val)) {
        opts.port_override = val;
        continue;
      }
      if (consume_value("--report-ms", val)) {
        if (!parse_double_arg(val, "--report-ms", opts.report_ms)) return false;
        continue;
      }
      if (consume_value("--interval-ms", val)) {
        if (!parse_double_arg(val, "--interval-ms", opts.interval_ms)) return false;
        continue;
      }
      if (consume_value("--duration", val)) {
        if (!parse_double_arg(val, "--duration", opts.duration_s)) return false;
        continue;
      }
      if (consume_value("--yaw-deg", val)) {
        if (!parse_double_arg(val, "--yaw-deg", opts.yaw_deg)) return false;
        continue;
      }
      if (consume_value("--pitch-deg", val)) {
        if (!parse_double_arg(val, "--pitch-deg", opts.pitch_deg)) return false;
        continue;
      }
      if (consume_value("--yaw-vel-deg", val)) {
        if (!parse_double_arg(val, "--yaw-vel-deg", opts.yaw_vel_deg)) return false;
        continue;
      }
      if (consume_value("--pitch-vel-deg", val)) {
        if (!parse_double_arg(val, "--pitch-vel-deg", opts.pitch_vel_deg)) return false;
        continue;
      }
    } catch (const std::invalid_argument &) {
      return false;
    }

    if (!arg.empty() && arg[0] == '-') {
      tools::logger()->error("[gimbal_serial_test] Unknown option: {}", arg);
      return false;
    }
    if (!positional_set) {
      opts.config_path = arg;
      positional_set = true;
    } else {
      tools::logger()->error("[gimbal_serial_test] Unexpected extra argument: {}", arg);
      return false;
    }
  }

  if (opts.send_zero && opts.send_angles) {
    tools::logger()->error("[gimbal_serial_test] --send-zero and --send-angles are mutually exclusive");
    return false;
  }
  if (opts.report_ms <= 0.0 || opts.interval_ms < 1.0 || opts.duration_s < 0.0) {
    tools::logger()->error(
      "[gimbal_serial_test] Require report-ms > 0, interval-ms >= 1, duration >= 0");
    return false;
  }
  return true;
}

template <size_t N>
std::string format_hex(const std::array<uint8_t, N> & bytes, size_t begin = 0, size_t end = N)
{
  end = std::min(end, N);
  std::string out;
  for (size_t i = begin; i < end; ++i) {
    if (!out.empty()) out += ' ';
    out += fmt::format("{:02X}", bytes[i]);
  }
  return out;
}

std::vector<std::string> scan_candidate_serial_devices()
{
  std::vector<std::string> candidates;
  std::error_code ec;
  const std::filesystem::path by_id("/dev/serial/by-id");
  if (std::filesystem::exists(by_id, ec) && std::filesystem::is_directory(by_id, ec)) {
    for (const auto & entry : std::filesystem::directory_iterator(by_id, ec)) {
      candidates.push_back(entry.path().string());
    }
  }
  const std::filesystem::path dev_dir("/dev");
  if (std::filesystem::exists(dev_dir, ec) && std::filesystem::is_directory(dev_dir, ec)) {
    for (const auto & entry : std::filesystem::directory_iterator(dev_dir, ec)) {
      const auto name = entry.path().filename().string();
      if (name.rfind("ttyACM", 0) == 0 || name.rfind("ttyUSB", 0) == 0) {
        candidates.push_back(entry.path().string());
      }
    }
  }
  std::sort(candidates.begin(), candidates.end());
  return candidates;
}

int report_serial_open_failure(
  const std::string & protocol, const std::string & port, uint32_t baudrate,
  const std::string & reason)
{
  tools::logger()->error(
    "[gimbal_serial_test] Cannot open gimbal serial port '{}' (protocol={}, baudrate={}): {}",
    port, protocol, baudrate, reason);

  const auto candidates = scan_candidate_serial_devices();
  if (candidates.empty()) {
    tools::logger()->warn(
      "[gimbal_serial_test] Candidate serial devices on host: NONE (/dev/serial/by-id/*, "
      "/dev/ttyACM*, /dev/ttyUSB* all empty — gimbal MCU/USB-UART appears disconnected)");
  } else {
    tools::logger()->info(
      "[gimbal_serial_test] Candidate serial devices detected ({}):", candidates.size());
    for (const auto & dev : candidates) {
      tools::logger()->info("  - {}", dev);
    }
  }

  tools::logger()->info(
    "[gimbal_serial_test] Troubleshooting: "
    "(1) Check USB/UART cable & MCU power; "
    "(2) Verify 'dialout' group permission (groups / ls -l /dev/tty*); "
    "(3) Use --port=<dev> to override YAML port; "
    "(4) Run --self-test to verify protocol software offline.");
  return 2;
}

struct TempConfigFile
{
  std::filesystem::path path;
  ~TempConfigFile()
  {
    if (!path.empty()) {
      std::error_code ec;
      std::filesystem::remove(path, ec);
    }
  }
};

void require_true(bool cond, const std::string & msg)
{
  if (!cond) throw std::runtime_error(msg);
}

struct PtyLoopback
{
  int master = -1;
  int slave = -1;
  std::string slave_path;
  TempConfigFile cfg;
  std::atomic<bool> stop{false};
  std::thread rx_pump;

  explicit PtyLoopback(bool uart_mode)
  {
    char name_buf[128]{};
    require_true(openpty(&master, &slave, name_buf, nullptr, nullptr) == 0, "openpty failed");
    slave_path = name_buf;
    termios tio{};
    require_true(tcgetattr(slave, &tio) == 0, "tcgetattr failed");
    cfmakeraw(&tio);
    require_true(tcsetattr(slave, TCSANOW, &tio) == 0, "tcsetattr failed");

    cfg.path = std::filesystem::temp_directory_path() /
               fmt::format(
                 "sp_gimbal_serial_selftest_{}_{}.yaml", getpid(),
                 uart_mode ? "uart44" : "quat44");
    std::ofstream out(cfg.path);
    out << "gimbal_protocol: " << (uart_mode ? "uart44" : "quaternion44") << "\n"
        << "com_port: " << slave_path << "\n"
        << "gimbal_baudrate: 921600\n"
        << "imu_timeout_ms: 300\n"
        << "imu_wait_ms: 100\n"
        << "imu_max_age_ms: 200\n"
        << "uart_mode: auto_aim\n"
        << "uart_bullet_speed: 23.5\n";
    if (uart_mode) {
      out << "serial_imu:\n"
          << "  port: " << slave_path << "\n"
          << "  baudrate: 921600\n"
          << "  protocol: uart44\n"
          << "  angle_unit: degrees\n"
          << "  velocity_unit: degrees\n"
          << "  tx:\n"
          << "    protocol: sp44\n"
          << "    angle_unit: degrees\n";
    }
    out.close();
    require_true(bool(out), "failed to write temp YAML config");
  }

  ~PtyLoopback()
  {
    stop = true;
    if (rx_pump.joinable()) rx_pump.join();
    if (master >= 0) close(master);
    if (slave >= 0) close(slave);
  }

  std::array<uint8_t, 44> read_tx_frame() const
  {
    std::array<uint8_t, 44> out{};
    size_t got = 0;
    const auto deadline = std::chrono::steady_clock::now() + 800ms;
    while (got < out.size() && std::chrono::steady_clock::now() < deadline) {
      pollfd pfd{master, POLLIN, 0};
      if (poll(&pfd, 1, 20) <= 0) continue;
      const ssize_t n = read(master, out.data() + got, out.size() - got);
      require_true(n > 0, "PTY master read failed");
      got += static_cast<size_t>(n);
    }
    require_true(got == out.size(), "Timed out reading 44B TX frame from PTY master");
    return out;
  }

  bool has_pending_tx_bytes() const
  {
    pollfd pfd{master, POLLIN, 0};
    return poll(&pfd, 1, 20) > 0;
  }
};

int run_self_test()
{
  // 1. UART44 read-only pose decoding + bad tail + noise resync + 44B RX hex preview
  {
    PtyLoopback pty(true);
    pty.rx_pump = std::thread([&pty] {
      // Inject initial noise + one bad-tail 44B frame, then steady valid UART44 frames
      const uint8_t noise[3]{0xAA, 0x53, 0xBB};
      if (write(pty.master, noise, sizeof(noise)) < 0) return;

      io::UARTGimbalToVision bad{};
      bad.pitch = -12.5f;
      bad.roll = 5.0f;
      bad.yaw = 35.0f;
      bad.tail = 0x00;
      if (write(pty.master, &bad, sizeof(bad)) < 0) return;

      while (!pty.stop) {
        io::UARTGimbalToVision valid{};
        valid.pitch = -12.5f;
        valid.roll = 5.0f;
        valid.yaw = 35.0f;
        valid.pitch_vel = 15.0f;
        valid.yaw_vel = -25.0f;
        if (write(pty.master, &valid, sizeof(valid)) < 0) break;
        std::this_thread::sleep_for(5ms);
      }
    });

    auto yaml = YAML::LoadFile(pty.cfg.path.string());
    io::Gimbal gimbal(pty.cfg.path.string(), false);
    const auto deadline = std::chrono::steady_clock::now() + 600ms;
    while (gimbal.communication_stats().rx_frames < 3 &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(5ms);
    }

    const auto stats = gimbal.communication_stats();
    require_true(stats.rx_frames >= 3, "UART44 self-test did not receive valid frames");
    require_true(stats.rx_bad_tails >= 1, "UART44 self-test did not count bad tail");
    require_true(stats.rx_discarded_bytes >= 3, "UART44 self-test did not count discarded bytes");
    require_true(stats.tx_attempts == 0 && !pty.has_pending_tx_bytes(),
                 "Read-only mode unexpectedly transmitted bytes");

    const auto st = gimbal.state();
    require_true(gimbal.mode() == io::GimbalMode::AUTO_AIM, "UART44 mode mismatch");
    require_true(std::abs(st.yaw - 35.0 * kDegToRad) < 1e-5, "UART44 yaw decode mismatch");
    require_true(std::abs(st.pitch - (-12.5 * kDegToRad)) < 1e-5, "UART44 pitch decode mismatch");
    require_true(std::abs(st.yaw_vel - (-25.0 * kDegToRad)) < 1e-5, "UART44 yaw_vel mismatch");
    require_true(std::abs(st.pitch_vel - 15.0 * kDegToRad) < 1e-5, "UART44 pitch_vel mismatch");

    const auto [q, pose_t] = gimbal.latest_pose();
    require_true(pose_t != std::chrono::steady_clock::time_point{}, "latest_pose timestamp empty");
    const Eigen::Vector3d ypr = tools::eulers(q, 2, 1, 0);
    require_true(std::abs(ypr[0] * kRadToDeg - 35.0) < 1e-3, "UART44 pose yaw deg mismatch");
    require_true(std::abs(ypr[1] * kRadToDeg - (-12.5)) < 1e-3, "UART44 pose pitch deg mismatch");
    require_true(std::abs(ypr[2] * kRadToDeg - 5.0) < 1e-3, "UART44 pose roll deg mismatch");

    const auto rx_raw = gimbal.latest_rx_frame();
    require_true(rx_raw[0] == 0x53 && rx_raw[1] == 0x50 && rx_raw[43] == 0x0D,
                 "UART44 latest_rx_frame header/tail mismatch");
    require_true(format_hex(rx_raw).size() == 44 * 3 - 1, "44B hex preview length mismatch");

    // Verify UART44 controlled angle send (fire forced false -> mode=1) & standalone encoder parity
    const float yaw_rad = static_cast<float>(30.0 * kDegToRad);
    const float pitch_rad = static_cast<float>(-15.0 * kDegToRad);
    const float yaw_vel_rad = static_cast<float>(10.0 * kDegToRad);
    const float pitch_vel_rad = static_cast<float>(-30.0 * kDegToRad);
    gimbal.send(true, false, yaw_rad, yaw_vel_rad, 0.0f, pitch_rad, pitch_vel_rad, 0.0f);
    const auto wire_tx = pty.read_tx_frame();
    const auto cached_tx = gimbal.latest_tx_frame();
    const auto encoded_tx = io::encode_vision_to_gimbal_frame(
      yaml, true, false, yaw_rad, yaw_vel_rad, 0.0f, pitch_rad, pitch_vel_rad, 0.0f);
    require_true(wire_tx == cached_tx && wire_tx == encoded_tx,
                 "UART44 TX frame mismatch between wire, latest_tx_frame, and standalone encoder");
    require_true(wire_tx[0] == 'S' && wire_tx[1] == 'P' && wire_tx[2] == 1 && wire_tx[43] == 0x0D,
                 "UART44 angle TX header/mode/tail mismatch");
  }

  // 2. Quaternion44 read-only + zero command + angle command parity
  {
    PtyLoopback pty(false);
    pty.rx_pump = std::thread([&pty] {
      const Eigen::Quaterniond q_test =
        (Eigen::AngleAxisd(20.0 * kDegToRad, Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(-8.0 * kDegToRad, Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(3.0 * kDegToRad, Eigen::Vector3d::UnitX()))
          .normalized();
      while (!pty.stop) {
        io::GimbalToVision frame{};
        frame.mode = 1;
        frame.q[0] = static_cast<float>(q_test.w());
        frame.q[1] = static_cast<float>(q_test.x());
        frame.q[2] = static_cast<float>(q_test.y());
        frame.q[3] = static_cast<float>(q_test.z());
        frame.yaw = static_cast<float>(20.0 * kDegToRad);
        frame.yaw_vel = 0.5f;
        frame.pitch = static_cast<float>(-8.0 * kDegToRad);
        frame.pitch_vel = -0.25f;
        frame.bullet_speed = 24.0f;
        frame.bullet_count = 9;
        frame.tail = 0x0d;
        if (write(pty.master, &frame, sizeof(frame)) < 0) break;
        std::this_thread::sleep_for(5ms);
      }
    });

    auto yaml = YAML::LoadFile(pty.cfg.path.string());
    io::Gimbal gimbal(pty.cfg.path.string(), false);
    const auto deadline = std::chrono::steady_clock::now() + 600ms;
    while (gimbal.communication_stats().rx_frames < 3 &&
           std::chrono::steady_clock::now() < deadline) {
      std::this_thread::sleep_for(5ms);
    }
    require_true(gimbal.communication_stats().rx_frames >= 3, "Quaternion44 RX failed");
    require_true(gimbal.communication_stats().tx_attempts == 0, "Quaternion44 read-only sent TX");

    // Zero command
    gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
    const auto zero_tx = pty.read_tx_frame();
    const auto expected_zero =
      io::encode_vision_to_gimbal_frame(yaml, false, false, 0, 0, 0, 0, 0, 0);
    require_true(zero_tx == expected_zero && zero_tx[2] == 0 && zero_tx[43] == 0x0D,
                 "Quaternion44 zero TX mismatch");

    // Angle command (fire=false -> mode=1)
    const float y = static_cast<float>(12.0 * kDegToRad);
    const float p = static_cast<float>(-6.0 * kDegToRad);
    gimbal.send(true, false, y, 0.1f, 0.0f, p, -0.2f, 0.0f);
    const auto ang_tx = pty.read_tx_frame();
    const auto expected_ang =
      io::encode_vision_to_gimbal_frame(yaml, true, false, y, 0.1f, 0.0f, p, -0.2f, 0.0f);
    require_true(ang_tx == expected_ang && ang_tx == gimbal.latest_tx_frame() && ang_tx[2] == 1,
                 "Quaternion44 angle TX mismatch");
  }

  // 3. Missing serial port graceful diagnostic check
  {
    TempConfigFile missing_cfg;
    missing_cfg.path = std::filesystem::temp_directory_path() /
                       fmt::format("sp_gimbal_missing_{}.yaml", getpid());
    {
      std::ofstream out(missing_cfg.path);
      out << "gimbal_protocol: uart44\n"
          << "serial_imu:\n"
          << "  port: /dev/nonexistent_sp_gimbal_selftest_port\n"
          << "  baudrate: 921600\n"
          << "  protocol: uart44\n"
          << "  tx:\n"
          << "    protocol: sp44\n";
    }
    int diag_rc = 0;
    try {
      io::Gimbal g(missing_cfg.path.string(), false);
    } catch (const std::exception & e) {
      diag_rc = report_serial_open_failure(
        "uart44", "/dev/nonexistent_sp_gimbal_selftest_port", 921600, e.what());
    }
    require_true(diag_rc == 2, "Missing serial port diagnostic did not return expected code 2");
  }

  tools::logger()->info(
    "[gimbal_serial_test self-test] PASS (uart44/quaternion44 RX pose, noise/bad-tail counters, "
    "44B hex preview, zero/angle TX parity, missing-port diagnostics all verified)");
  return 0;
}

}  // namespace

int main(int argc, char * argv[]) try
{
  Options opts;
  if (!parse_cli(argc, argv, opts)) {
    print_usage(argv[0]);
    return 1;
  }
  if (opts.help) {
    print_usage(argv[0]);
    return 0;
  }
  if (opts.self_test) {
    return run_self_test();
  }

  YAML::Node yaml;
  try {
    yaml = YAML::LoadFile(opts.config_path);
  } catch (const std::exception & e) {
    tools::logger()->error(
      "[gimbal_serial_test] Failed to load config '{}': {}", opts.config_path, e.what());
    return 1;
  }

  const std::string protocol =
    yaml["gimbal_protocol"] ? yaml["gimbal_protocol"].as<std::string>() : "quaternion44";
  const bool uart_mode = (protocol == "uart44");
  std::string port;
  if (!opts.port_override.empty()) {
    port = opts.port_override;
  } else if (uart_mode && yaml["serial_imu"] && yaml["serial_imu"]["port"]) {
    port = yaml["serial_imu"]["port"].as<std::string>();
  } else if (!uart_mode && yaml["com_port"]) {
    port = yaml["com_port"].as<std::string>();
  } else {
    port = "(unconfigured)";
  }
  const uint32_t baudrate =
    (uart_mode && yaml["serial_imu"] && yaml["serial_imu"]["baudrate"])
      ? yaml["serial_imu"]["baudrate"].as<uint32_t>()
      : (yaml["gimbal_baudrate"] ? yaml["gimbal_baudrate"].as<uint32_t>() : 921600u);

  TempConfigFile override_cfg;
  std::string effective_config_path = opts.config_path;
  if (!opts.port_override.empty()) {
    YAML::Node cloned = YAML::Clone(yaml);
    cloned["com_port"] = opts.port_override;
    if (cloned["serial_imu"]) {
      cloned["serial_imu"]["port"] = opts.port_override;
    }
    override_cfg.path = std::filesystem::temp_directory_path() /
                        fmt::format("sp_gimbal_port_override_{}.yaml", getpid());
    std::ofstream out(override_cfg.path);
    out << cloned;
    out.close();
    effective_config_path = override_cfg.path.string();
  }

  std::unique_ptr<io::Gimbal> gimbal;
  try {
    gimbal = std::make_unique<io::Gimbal>(effective_config_path, false);
  } catch (const std::invalid_argument & e) {
    tools::logger()->error("[gimbal_serial_test] Configuration error: {}", e.what());
    return 1;
  } catch (const std::exception & e) {
    return report_serial_open_failure(protocol, port, baudrate, e.what());
  }

  if (opts.check_live) {
    if (opts.send_zero || opts.send_angles) {
      tools::logger()->error("[gimbal_serial_test] --check-live is strictly read-only and cannot be combined with --send-*");
      return 1;
    }
    if (opts.duration_s <= 0.0) {
      opts.duration_s = 1.5;
    }
  }

  const bool tx_enabled = opts.send_zero || opts.send_angles;
  tools::logger()->info(
    "[gimbal_serial_test] Opened port='{}' baud={} protocol={} | mode={}",
    port, baudrate, protocol,
    !tx_enabled
      ? "READ-ONLY MONITOR (TX strictly disabled)"
      : (opts.send_zero
           ? "SEND-ZERO (control=false, fire=false)"
           : fmt::format(
               "SEND-ANGLES (control=true, fire=false, yaw={:+.2f}deg, pitch={:+.2f}deg, "
               "vyaw={:+.2f}deg/s, vpitch={:+.2f}deg/s)",
               opts.yaw_deg, opts.pitch_deg, opts.yaw_vel_deg, opts.pitch_vel_deg)));

  tools::Exiter exiter;
  const auto started = std::chrono::steady_clock::now();
  auto next_report = started + std::chrono::duration_cast<std::chrono::steady_clock::duration>(
                                 std::chrono::duration<double, std::milli>(opts.report_ms));
  auto next_send = started;
  const auto send_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double, std::milli>(opts.interval_ms));
  const auto report_period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double, std::milli>(opts.report_ms));

  auto print_report = [&](bool is_final) {
    const auto now = std::chrono::steady_clock::now();
    const double elapsed = std::max(1e-6, std::chrono::duration<double>(now - started).count());
    const auto stats = gimbal->communication_stats();
    const auto st = gimbal->state();
    const auto mode_str = gimbal->str(gimbal->mode());
    const auto [q, pose_time] = gimbal->latest_pose();
    const Eigen::Vector3d ypr = tools::eulers(q, 2, 1, 0);
    const double rx_hz = stats.rx_frames / elapsed;
    const double rx_age_ms =
      stats.rx_frames > 0
        ? std::chrono::duration<double, std::milli>(now - stats.last_rx).count()
        : -1.0;

    tools::logger()->info(
      "[GimbalSerial{}] {:.2f}s proto={} port={}@{} mode={} v_bullet={:.1f}m/s | "
      "q=[{:+.4f},{:+.4f},{:+.4f},{:+.4f}] "
      "Y/P/R={:+.2f}/{:+.2f}/{:+.2f} deg ({:+.4f}/{:+.4f}/{:+.4f} rad) "
      "vel Y/P={:+.2f}/{:+.2f} deg/s ({:+.4f}/{:+.4f} rad/s)",
      is_final ? " final" : "", elapsed, protocol, port, baudrate, mode_str, st.bullet_speed,
      q.w(), q.x(), q.y(), q.z(),
      ypr[0] * kRadToDeg, ypr[1] * kRadToDeg, ypr[2] * kRadToDeg, ypr[0], ypr[1], ypr[2],
      st.yaw_vel * kRadToDeg, st.pitch_vel * kRadToDeg, st.yaw_vel, st.pitch_vel);

    tools::logger()->info(
      "  RX: {:.1f} Hz | frames={} bytes={} age={:.2f}ms bad_tails={} discarded={}",
      rx_hz, stats.rx_frames, stats.rx_bytes, rx_age_ms, stats.rx_bad_tails,
      stats.rx_discarded_bytes);

    if (stats.rx_frames > 0 && pose_time != std::chrono::steady_clock::time_point{}) {
      const auto rx_raw = gimbal->latest_rx_frame();
      tools::logger()->info("  RX 44B hex: {}", format_hex(rx_raw));
    } else {
      tools::logger()->info("  RX 44B hex: (waiting for valid 44-byte SP frame)");
    }

    if (tx_enabled) {
      const double tx_hz = stats.tx_frames / elapsed;
      const auto tx_raw = gimbal->latest_tx_frame();
      tools::logger()->info(
        "  TX: {:.1f} Hz | frames={}/{} errors={} write_mean={:.4f}ms write_max={:.4f}ms",
        tx_hz, stats.tx_frames, stats.tx_attempts, stats.tx_errors,
        stats.tx_write_mean_ms, stats.tx_write_max_ms);
      tools::logger()->info("  TX 44B hex: {}", format_hex(tx_raw));
    }
    return stats;
  };

  const float cmd_yaw_rad = static_cast<float>(opts.yaw_deg * kDegToRad);
  const float cmd_pitch_rad = static_cast<float>(opts.pitch_deg * kDegToRad);
  const float cmd_yaw_vel_rad = static_cast<float>(opts.yaw_vel_deg * kDegToRad);
  const float cmd_pitch_vel_rad = static_cast<float>(opts.pitch_vel_deg * kDegToRad);

  while (!exiter.exit()) {
    const auto now = std::chrono::steady_clock::now();
    if (opts.duration_s > 0.0 &&
        std::chrono::duration<double>(now - started).count() >= opts.duration_s) {
      break;
    }

    if (tx_enabled && now >= next_send) {
      if (opts.send_zero) {
        gimbal->send(false, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
      } else if (opts.send_angles) {
        // Force fire=false unconditionally for safety.
        gimbal->send(
          true, false, cmd_yaw_rad, cmd_yaw_vel_rad, 0.0f, cmd_pitch_rad, cmd_pitch_vel_rad, 0.0f);
      }
      next_send += send_period;
      if (next_send <= std::chrono::steady_clock::now()) {
        next_send = std::chrono::steady_clock::now() + send_period;
      }
    }

    if (now >= next_report) {
      print_report(false);
      next_report = now + report_period;
    }
    std::this_thread::sleep_for(1ms);
  }

  if (tx_enabled) {
    // Always release gimbal control with a safe zero frame before exiting.
    gimbal->send(false, false, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f);
  }

  const auto final_stats = print_report(true);
  if (opts.check_live) {
    const auto now = std::chrono::steady_clock::now();
    const auto [q_chk, t_chk] = gimbal->latest_pose();
    const double pose_age_ms =
      t_chk != std::chrono::steady_clock::time_point{}
        ? std::chrono::duration<double, std::milli>(now - t_chk).count()
        : 1e9;
    const uint64_t min_frames =
      static_cast<uint64_t>(std::max(5.0, std::floor(opts.duration_s * 10.0)));
    if (final_stats.rx_frames < min_frames) {
      tools::logger()->error(
        "[GIMBAL LIVE CHECK] FAIL — insufficient valid 44B RX frames ({} < {}) on '{}'",
        final_stats.rx_frames, min_frames, port);
      return 1;
    }
    if (pose_age_ms > 200.0 || !q_chk.coeffs().allFinite() || std::abs(q_chk.norm() - 1.0) > 0.02) {
      tools::logger()->error(
        "[GIMBAL LIVE CHECK] FAIL — stale or invalid quaternion pose (age={:.1f}ms, norm={:.4f})",
        pose_age_ms, q_chk.norm());
      return 1;
    }
    tools::logger()->info(
      "[GIMBAL LIVE CHECK] PASS — rx_frames={} age={:.1f}ms bad_tails={} tx_attempts={}",
      final_stats.rx_frames, pose_age_ms, final_stats.rx_bad_tails, final_stats.tx_attempts);
    return 0;
  }
  if (opts.duration_s > 0.0 && final_stats.rx_frames == 0) {
    tools::logger()->warn(
      "[gimbal_serial_test] No valid 44-byte SP RX frames received during {:.2f}s run",
      opts.duration_s);
    return 1;
  }
  if (tx_enabled && final_stats.tx_errors > 0) {
    return 1;
  }
  return 0;
}
catch (const std::exception & e)
{
  tools::logger()->error("[gimbal_serial_test] {}", e.what());
  return 1;
}
