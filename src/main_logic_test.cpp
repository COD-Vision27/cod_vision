/**
 * @file main_logic_test.cpp
 * @brief 自瞄主程序全链路可视化联调与无 IMU 降级验证工具。
 *
 * 【设计目标】
 * 完整串联实机在线核心流水线：
 *   Camera（或离线 --video）-> YOLO 检测 -> Solver/PnP 解算 -> Tracker(11维整车EKF)
 *   -> Planner(双轴受约束TinyMPC) -> 44字节云台下行协议帧编码 (uart44/sp44 或 quaternion44)
 *
 * 【关键工程特性】
 * 1. 无云台串口原生降级（NO-IMU VIRTUAL）：
 *    支持显式传入 `--no-gimbal`，或在实机未插串口线打开失败时自动降级为可配置的虚拟固定姿态
 *    （默认 yaw/pitch/roll = 0 deg），避免传统调试入口因 `io::Gimbal` 构造或 `q(t)` 阻塞而退出。
 * 2. 敌方颜色自适应（--enemy-color=auto）：
 *    当 Tracker 处于 `lost` 状态时自动根据视野内高优先级红/蓝装甲板切换跟踪颜色，消除台架测试时
 *    实物装甲板颜色与配置文件相反导致“有检测框但过滤不跟踪”的常见误区。
 * 3. 实时可视化窗口与待发数据 HUD：
 *    在原始相机分辨率上 1:1 绘制检测四点多边形、绿色整车 EKF 重投影装甲框、红色弹道补偿瞄准框与十字准星，
 *    并在可调四角位置（`--hud-pos`）叠加半透明 HUD 面板，实时展示三维目标距离、规划角度/角速度/角加速度
 *    （同时给出 deg 与 rad）以及即将发送给云台的 44 字节 `SP ... 0x0D` 双行十六进制预览。
 * 4. 物理串口安全门控：
 *    默认运行于 `DRY-RUN`（绝不向串口写入字节）；仅当显式指定 `--send` 且真实串口在位时才下发控制，
 *    且线缆侧强制掩码 `fire=false`（`mode=1`），退出时自动补发全零停控帧。
 */

#include <fmt/core.h>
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
#include <memory>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <optional>
#include <queue>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/thread_safe_queue.hpp"

using namespace std::chrono_literals;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;

struct Options
{
  std::string config_path = "configs/standard3.yaml";
  bool no_gimbal = false;
  double virtual_yaw_deg = 0.0;
  double virtual_pitch_deg = 0.0;
  double virtual_roll_deg = 0.0;
  std::optional<double> bullet_speed_override;
  std::string enemy_color = "auto";  // auto | red | blue | config
  std::string video_path;
  std::string imu_txt_path;
  std::string save_snapshot_path;
  std::string device_override;
  std::string hud_pos = "top-left";  // top-left | top-right | bottom-left
  double duration_s = 0.0;
  bool headless = false;
  bool send = false;
  bool self_test = false;
  bool positional_set = false;
  bool help = false;
};

void print_usage(const char * prog)
{
  std::cout
    << "Usage: " << prog << " [<config-path=configs/standard3.yaml>] [options]\n\n"
    << "End-to-end auto-aim main logic visualizer & dry-run validator\n"
    << "(Camera/Video -> YOLO -> Solver -> Tracker -> Planner -> 44B Gimbal Frame HUD).\n"
    << "Default mode opens a visualization window and runs in DRY-RUN (never writes serial).\n\n"
    << "Options:\n"
    << "  -h, --help                     Show this help message and exit\n"
    << "  --self-test                    Run automated Tongji main-logic self-check on demo assets\n"
    << "  --no-gimbal                    Use virtual IMU pose without opening serial port\n"
    << "  --virtual-yaw-deg=<deg>        Virtual IMU yaw in degrees (default: 0)\n"
    << "  --virtual-pitch-deg=<deg>      Virtual IMU pitch in degrees (default: 0)\n"
    << "  --virtual-roll-deg=<deg>       Virtual IMU roll in degrees (default: 0)\n"
    << "  --bullet-speed=<m/s>           Override bullet speed in m/s (default: YAML or 22.0)\n"
    << "  --enemy-color=<mode>           auto | red | blue | config (default: auto)\n"
    << "  --video=<avi_path>             Offline video replay instead of hardware camera\n"
    << "  --imu-txt=<txt_path>           Offline quaternion file (t w x y z) for --video\n"
    << "  --duration=<seconds>           Auto-exit after N seconds (0 = until q/ESC/Ctrl+C)\n"
    << "  --save-snapshot=<png_path>     Save best tracking HUD frame PNG before exit (or 's')\n"
    << "  --hud-pos=<pos>                top-left | top-right | bottom-left (default: top-left)\n"
    << "  --headless                     Disable cv::imshow GUI window\n"
    << "  --send                         Enable real serial gimbal.send (still forces fire=false)\n"
    << "  --device=<CPU|GPU|AUTO>        Optional OpenVINO inference device override\n";
}

bool parse_double_arg(const std::string & val, const std::string & name, double & out)
{
  try {
    size_t idx = 0;
    out = std::stod(val, &idx);
    if (idx != val.size() || !std::isfinite(out)) throw std::invalid_argument("non-finite");
    return true;
  } catch (...) {
    tools::logger()->error("[main_logic_test] Invalid numeric value for {}: '{}'", name, val);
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
    if (arg == "--no-gimbal") {
      opts.no_gimbal = true;
      continue;
    }
    if (arg == "--headless") {
      opts.headless = true;
      continue;
    }
    if (arg == "--send") {
      opts.send = true;
      continue;
    }
    if (arg == "--self-test") {
      opts.self_test = true;
      continue;
    }

    auto consume_value = [&](const std::string & prefix, std::string & value_out) -> bool {
      if (arg.rfind(prefix + "=", 0) == 0) {
        value_out = arg.substr(prefix.size() + 1);
        return true;
      }
      if (arg == prefix) {
        if (i + 1 >= argc) {
          tools::logger()->error("[main_logic_test] Missing value after {}", prefix);
          throw std::invalid_argument("missing value");
        }
        value_out = argv[++i];
        return true;
      }
      return false;
    };

    std::string val;
    try {
      if (consume_value("--virtual-yaw-deg", val)) {
        if (!parse_double_arg(val, "--virtual-yaw-deg", opts.virtual_yaw_deg)) return false;
        continue;
      }
      if (consume_value("--virtual-pitch-deg", val)) {
        if (!parse_double_arg(val, "--virtual-pitch-deg", opts.virtual_pitch_deg)) return false;
        continue;
      }
      if (consume_value("--virtual-roll-deg", val)) {
        if (!parse_double_arg(val, "--virtual-roll-deg", opts.virtual_roll_deg)) return false;
        continue;
      }
      if (consume_value("--bullet-speed", val)) {
        double bs = 0.0;
        if (!parse_double_arg(val, "--bullet-speed", bs) || bs <= 0.0) {
          tools::logger()->error("[main_logic_test] --bullet-speed must be positive");
          return false;
        }
        opts.bullet_speed_override = bs;
        continue;
      }
      if (consume_value("--enemy-color", val)) {
        opts.enemy_color = val;
        continue;
      }
      if (consume_value("--video", val)) {
        opts.video_path = val;
        continue;
      }
      if (consume_value("--imu-txt", val)) {
        opts.imu_txt_path = val;
        continue;
      }
      if (consume_value("--duration", val)) {
        if (!parse_double_arg(val, "--duration", opts.duration_s) || opts.duration_s < 0.0) {
          tools::logger()->error("[main_logic_test] --duration must be >= 0");
          return false;
        }
        continue;
      }
      if (consume_value("--save-snapshot", val)) {
        opts.save_snapshot_path = val;
        continue;
      }
      if (consume_value("--hud-pos", val)) {
        opts.hud_pos = val;
        continue;
      }
      if (consume_value("--device", val)) {
        opts.device_override = val;
        continue;
      }
    } catch (const std::invalid_argument &) {
      return false;
    }

    if (!arg.empty() && arg[0] == '-') {
      tools::logger()->error("[main_logic_test] Unknown option: {}", arg);
      return false;
    }
    if (!positional_set) {
      opts.config_path = arg;
      opts.positional_set = true;
      positional_set = true;
    } else {
      tools::logger()->error("[main_logic_test] Unexpected extra argument: {}", arg);
      return false;
    }
  }

  if (opts.enemy_color != "auto" && opts.enemy_color != "red" &&
      opts.enemy_color != "blue" && opts.enemy_color != "config") {
    tools::logger()->error(
      "[main_logic_test] --enemy-color must be auto, red, blue, or config");
    return false;
  }
  if (opts.hud_pos != "top-left" && opts.hud_pos != "top-right" &&
      opts.hud_pos != "bottom-left") {
    tools::logger()->error(
      "[main_logic_test] --hud-pos must be top-left, top-right, or bottom-left");
    return false;
  }
  return true;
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

float read_le_float(const std::array<uint8_t, 44> & bytes, size_t offset)
{
  uint32_t bits = 0;
  for (size_t i = 0; i < 4; ++i) {
    bits |= static_cast<uint32_t>(bytes[offset + i]) << (8 * i);
  }
  float val = 0.0f;
  std::memcpy(&val, &bits, sizeof(val));
  return val;
}

std::string format_hex_range(const std::array<uint8_t, 44> & bytes, size_t begin, size_t end)
{
  end = std::min(end, bytes.size());
  std::string s;
  for (size_t i = begin; i < end; ++i) {
    if (!s.empty()) s += ' ';
    s += fmt::format("{:02X}", bytes[i]);
  }
  return s;
}

std::string color_to_str(auto_aim::Color c)
{
  if (c == auto_aim::Color::red) return "red";
  if (c == auto_aim::Color::blue) return "blue";
  if (c == auto_aim::Color::extinguish) return "extinguish";
  return "purple";
}

struct HudData
{
  std::string imu_status;
  std::string tx_status;
  std::string enemy_color_str;
  std::string protocol_name;
  std::string hud_pos = "top-left";
  bool live_send_active = false;
  bool uart_tx_degrees = true;
  Eigen::Vector3d gimbal_ypr_deg = Eigen::Vector3d::Zero();
  double fps = 0.0;
  double yolo_ms = 0.0;
  double tracker_ms = 0.0;
  double planner_ms = 0.0;
  double planner_hz = 0.0;
  std::string tracker_state = "lost";
  size_t detected_count = 0;
  size_t matched_count = 0;
  std::optional<auto_aim::Target> target;
  auto_aim::Plan plan{false};
  Eigen::Vector4d aim_xyza = Eigen::Vector4d::Zero();
  double bullet_speed = 22.0;
  std::array<uint8_t, 44> frame44{};
};

cv::Mat render_hud_frame(
  const cv::Mat & raw_img, const std::vector<auto_aim::Armor> & detected_armors,
  const auto_aim::Solver & solver, const HudData & hud)
{
  cv::Mat canvas = raw_img.clone();

  // 1. Draw raw YOLO armor detections (4-point polygon + class/confidence tag)
  for (const auto & armor : detected_armors) {
    const cv::Scalar det_color =
      (armor.color == auto_aim::Color::red)
        ? cv::Scalar(0, 140, 255)
        : (armor.color == auto_aim::Color::blue ? cv::Scalar(255, 200, 0)
                                                : cv::Scalar(180, 180, 180));
    if (armor.points.size() == 4) {
      tools::draw_points(canvas, armor.points, det_color, 2);
      for (const auto & pt : armor.points) {
        cv::circle(canvas, pt, 3, det_color, -1, cv::LINE_AA);
      }
      const std::string tag = fmt::format(
        "{} {} {} {:.2f}", auto_aim::COLORS[armor.color], auto_aim::ARMOR_NAMES[armor.name],
        auto_aim::ARMOR_TYPES[armor.type], armor.confidence);
      const cv::Point label_pos(
        std::clamp(static_cast<int>(armor.points[0].x), 8, std::max(8, canvas.cols - 220)),
        std::clamp(static_cast<int>(armor.points[0].y) - 8, 22, std::max(22, canvas.rows - 10)));
      cv::putText(
        canvas, tag, label_pos, cv::FONT_HERSHEY_SIMPLEX, 0.58, cv::Scalar(0, 0, 0), 3,
        cv::LINE_AA);
      cv::putText(
        canvas, tag, label_pos, cv::FONT_HERSHEY_SIMPLEX, 0.58, det_color, 1, cv::LINE_AA);
    }
  }

  // 2. Draw whole-vehicle EKF reprojected armors in bright green {0, 255, 0}
  if (hud.target.has_value()) {
    const auto armor_xyza_list = hud.target->armor_xyza_list();
    for (const Eigen::Vector4d & xyza : armor_xyza_list) {
      const auto img_pts = solver.reproject_armor(
        xyza.head<3>(), xyza[3], hud.target->armor_type, hud.target->name);
      if (img_pts.size() == 4) {
        tools::draw_points(canvas, img_pts, {0, 255, 0}, 2);
      }
    }

    // 3. Draw Planner ballistic/latency-compensated aim armor & red crosshair {0, 0, 255}
    if (hud.plan.control) {
      const auto aim_pts = solver.reproject_armor(
        hud.aim_xyza.head<3>(), hud.aim_xyza[3], hud.target->armor_type, hud.target->name);
      if (aim_pts.size() == 4) {
        tools::draw_points(canvas, aim_pts, {0, 0, 255}, 2);
        cv::Point2f center(0.0f, 0.0f);
        for (const auto & p : aim_pts) center += p;
        center *= 0.25f;
        const cv::Point aim_pt(
          static_cast<int>(std::round(center.x)), static_cast<int>(std::round(center.y)));
        cv::drawMarker(
          canvas, aim_pt, cv::Scalar(0, 0, 255), cv::MARKER_CROSS, 30, 2, cv::LINE_AA);
        cv::circle(canvas, aim_pt, 6, cv::Scalar(0, 0, 255), 2, cv::LINE_AA);
      }
    }
  }

  // 4. Build HUD lines
  struct HudLine
  {
    std::string text;
    cv::Scalar color;
  };
  const cv::Scalar col_white(240, 245, 250);
  const cv::Scalar col_cyan(255, 230, 120);
  const cv::Scalar col_green(100, 255, 120);
  const cv::Scalar col_yellow(80, 220, 255);
  const cv::Scalar col_red(90, 100, 255);

  std::vector<HudLine> lines;
  lines.push_back(
    {fmt::format(
       "IMU: {} | Pose Y/P/R: {:+.2f}/{:+.2f}/{:+.2f} deg", hud.imu_status,
       hud.gimbal_ypr_deg[0], hud.gimbal_ypr_deg[1], hud.gimbal_ypr_deg[2]),
     col_cyan});
  lines.push_back(
    {fmt::format(
       "TX : {} | Enemy: {} | Proto: {}", hud.tx_status, hud.enemy_color_str, hud.protocol_name),
     hud.tx_status.find("LIVE SEND") != std::string::npos ? col_red : col_yellow});
  lines.push_back(
    {fmt::format(
       "Timing: FPS {:.1f} | YOLO {:.2f} ms | Track {:.2f} ms | Plan {:.2f} ms ({:.1f} Hz)",
       hud.fps, hud.yolo_ms, hud.tracker_ms, hud.planner_ms, hud.planner_hz),
     col_white});

  const cv::Scalar state_col =
    (hud.tracker_state == "tracking")
      ? col_green
      : (hud.tracker_state == "detecting" || hud.tracker_state == "temp_lost" ? col_yellow
                                                                               : col_white);
  if (hud.target.has_value()) {
    const Eigen::Vector4d closest = hud.target->closest_armor();
    const double dist = closest.head<3>().norm();
    const double vyaw = hud.target->ekf_x()[7];
    lines.push_back(
      {fmt::format(
         "Tracker: [{}] | Det: {} (match {}) | ID: {} ({})", hud.tracker_state,
         hud.detected_count, hud.matched_count, auto_aim::ARMOR_NAMES[hud.target->name],
         auto_aim::ARMOR_TYPES[hud.target->armor_type]),
       state_col});
    lines.push_back(
      {fmt::format(
         "Target XYZ: [{:+.3f}, {:+.3f}, {:+.3f}] m | Dist: {:.3f} m | vyaw: {:+.2f} rad/s",
         closest[0], closest[1], closest[2], dist, vyaw),
       col_green});
  } else {
    lines.push_back(
      {fmt::format(
         "Tracker: [{}] | Det: {} (match {}) | Target: NONE", hud.tracker_state,
         hud.detected_count, hud.matched_count),
       state_col});
    lines.push_back({"Target XYZ: [  N/A  ] | Dist: N/A | vyaw: 0.00 rad/s", col_white});
  }

  lines.push_back(
    {hud.live_send_active
       ? fmt::format(
           "Plan: control={} plan_fire={} (wire_fire=0) | bullet_speed={:.1f} m/s",
           hud.plan.control ? 1 : 0, hud.plan.fire ? 1 : 0, hud.bullet_speed)
       : fmt::format(
           "Plan: control={} fire={} | bullet_speed={:.1f} m/s",
           hud.plan.control ? 1 : 0, hud.plan.fire ? 1 : 0, hud.bullet_speed),
     hud.plan.control ? col_green : col_white});
  lines.push_back(
    {fmt::format(
       "Tgt  Y/P: {:+.2f}/{:+.2f} deg ({:+.4f}/{:+.4f} rad)",
       hud.plan.target_yaw * kRadToDeg, hud.plan.target_pitch * kRadToDeg,
       hud.plan.target_yaw, hud.plan.target_pitch),
     col_white});
  lines.push_back(
    {fmt::format(
       "Plan Y/P: {:+.2f}/{:+.2f} deg ({:+.4f}/{:+.4f} rad)",
       hud.plan.yaw * kRadToDeg, hud.plan.pitch * kRadToDeg, hud.plan.yaw, hud.plan.pitch),
     hud.plan.control ? col_green : col_white});
  lines.push_back(
    {fmt::format(
       "Vel  Y/P: {:+.2f}/{:+.2f} deg/s ({:+.4f}/{:+.4f} rad/s) | Acc: {:+.2f}/{:+.2f} rad/s^2",
       hud.plan.yaw_vel * kRadToDeg, hud.plan.pitch_vel * kRadToDeg,
       hud.plan.yaw_vel, hud.plan.pitch_vel, hud.plan.yaw_acc, hud.plan.pitch_acc),
     col_white});

  if (hud.protocol_name == "uart44") {
    const char * u = hud.uart_tx_degrees ? "deg" : "rad";
    const float f_pitch = read_le_float(hud.frame44, 19);
    const float f_yaw = read_le_float(hud.frame44, 27);
    const float f_vpitch = read_le_float(hud.frame44, 31);
    const float f_vyaw = read_le_float(hud.frame44, 35);
    lines.push_back(
      {fmt::format(
         "44B sp44: head='SP' mode={} yaw={:+.2f}{} pitch={:+.2f}{} vy={:+.2f} vp={:+.2f} tail=0x{:02X}",
         hud.frame44[2], f_yaw, u, f_pitch, u, f_vyaw, f_vpitch, hud.frame44[43]),
       col_cyan});
  } else {
    const float f_yaw = read_le_float(hud.frame44, 3);
    const float f_vyaw = read_le_float(hud.frame44, 7);
    const float f_pitch = read_le_float(hud.frame44, 15);
    const float f_vpitch = read_le_float(hud.frame44, 19);
    lines.push_back(
      {fmt::format(
         "44B quat44: head='SP' mode={} yaw={:+.4f}rad pitch={:+.4f}rad vy={:+.3f} vp={:+.3f} tail=0x{:02X}",
         hud.frame44[2], f_yaw, f_pitch, f_vyaw, f_vpitch, hud.frame44[43]),
       col_cyan});
  }

  lines.push_back(
    {fmt::format("TX[00..21]: {}", format_hex_range(hud.frame44, 0, 22)), col_yellow});
  lines.push_back(
    {fmt::format("TX[22..43]: {}", format_hex_range(hud.frame44, 22, 44)), col_yellow});

  // 5. Render semi-transparent dark backdrop at configured HUD corner (auto-sized to text width)
  const double scale = canvas.cols < 960 ? 0.42 : 0.50;
  const int line_h = canvas.cols < 960 ? 18 : 22;
  const int pad = 10;
  int max_text_w = 0;
  for (const auto & line : lines) {
    int baseline = 0;
    const cv::Size sz = cv::getTextSize(line.text, cv::FONT_HERSHEY_SIMPLEX, scale, 1, &baseline);
    max_text_w = std::max(max_text_w, sz.width);
  }
  const int box_w = std::min(canvas.cols - 20, max_text_w + pad * 2 + 6);
  const int box_h = std::min(canvas.rows - 20, static_cast<int>(lines.size()) * line_h + pad * 2);
  const int box_x =
    (hud.hud_pos == "top-right") ? std::max(10, canvas.cols - box_w - 10) : 10;
  const int box_y =
    (hud.hud_pos == "bottom-left") ? std::max(10, canvas.rows - box_h - 10) : 10;

  if (box_w > 40 && box_h > 40) {
    const cv::Rect panel_rect(box_x, box_y, box_w, box_h);
    cv::Mat roi = canvas(panel_rect);
    cv::Mat dark(roi.size(), roi.type(), cv::Scalar(18, 22, 28));
    cv::addWeighted(dark, 0.72, roi, 0.28, 0.0, roi);
    cv::rectangle(canvas, panel_rect, cv::Scalar(90, 110, 130), 1, cv::LINE_AA);

    for (size_t i = 0; i < lines.size(); ++i) {
      const int y = box_y + pad + static_cast<int>((i + 1) * line_h) - 5;
      if (y >= box_y + box_h - 2) break;
      cv::putText(
        canvas, lines[i].text, cv::Point(box_x + pad, y), cv::FONT_HERSHEY_SIMPLEX, scale,
        lines[i].color, 1, cv::LINE_AA);
    }
  }

  return canvas;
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
    if (!opts.positional_set) opts.config_path = "configs/demo.yaml";
    if (opts.video_path.empty()) {
      opts.video_path = "assets/demo/demo.avi";
      if (opts.imu_txt_path.empty()) opts.imu_txt_path = "assets/demo/demo.txt";
    }
    opts.no_gimbal = true;
    opts.headless = true;
    opts.send = false;
    if (opts.duration_s <= 0.0) opts.duration_s = 2.0;
  }

  YAML::Node yaml = YAML::LoadFile(opts.config_path);
  TempConfigFile temp_cfg;
  std::string effective_config_path = opts.config_path;
  if (!opts.device_override.empty()) {
    YAML::Node cloned = YAML::Clone(yaml);
    cloned["device"] = opts.device_override;
    temp_cfg.path = std::filesystem::temp_directory_path() /
                    fmt::format("sp_main_logic_cfg_{}.yaml", getpid());
    std::ofstream out(temp_cfg.path);
    out << cloned;
    out.close();
    effective_config_path = temp_cfg.path.string();
    yaml = cloned;
  }

  const std::string protocol_name =
    yaml["gimbal_protocol"] ? yaml["gimbal_protocol"].as<std::string>() : "quaternion44";
  const bool uart_tx_degrees =
    !(yaml["serial_imu"] && yaml["serial_imu"]["tx"] && yaml["serial_imu"]["tx"]["angle_unit"] &&
      yaml["serial_imu"]["tx"]["angle_unit"].as<std::string>() == "radians");
  const double default_bullet_speed =
    opts.bullet_speed_override.has_value()
      ? *opts.bullet_speed_override
      : (yaml["uart_bullet_speed"] ? yaml["uart_bullet_speed"].as<double>() : 22.0);

  const Eigen::Quaterniond q_virtual =
    (Eigen::AngleAxisd(opts.virtual_yaw_deg * kDegToRad, Eigen::Vector3d::UnitZ()) *
     Eigen::AngleAxisd(opts.virtual_pitch_deg * kDegToRad, Eigen::Vector3d::UnitY()) *
     Eigen::AngleAxisd(opts.virtual_roll_deg * kDegToRad, Eigen::Vector3d::UnitX()))
      .normalized();

  // Initialize core perception & planning modules (YOLO internal debug window disabled)
  const bool async_infer = yaml["async_infer"].as<bool>(true);
  auto_aim::YOLO yolo(effective_config_path, false);
  auto_aim::Solver solver(effective_config_path);
  auto_aim::Tracker tracker(effective_config_path, solver);
  auto_aim::Planner planner(effective_config_path);

  if (opts.enemy_color == "red") {
    tracker.set_enemy_color(auto_aim::Color::red);
  } else if (opts.enemy_color == "blue") {
    tracker.set_enemy_color(auto_aim::Color::blue);
  }

  // Warm up OpenVINO inference once before opening live camera stream to prevent first-frame dt lag
  {
    cv::Mat dummy = cv::Mat::zeros(640, 640, CV_8UC3);
    (void)yolo.detect(dummy);
  }

  const bool offline_mode = !opts.video_path.empty();
  std::unique_ptr<io::Gimbal> gimbal;
  bool virtual_imu = opts.no_gimbal || offline_mode;
  if (!virtual_imu) {
    try {
      gimbal = std::make_unique<io::Gimbal>(effective_config_path, true);
      tools::logger()->info("[main_logic_test] Connected to live Gimbal serial IMU.");
    } catch (const std::exception & e) {
      tools::logger()->warn(
        "[main_logic_test] Gimbal serial unavailable ({}); entering NO-IMU VIRTUAL mode.",
        e.what());
      gimbal.reset();
      virtual_imu = true;
    }
  } else {
    tools::logger()->info(
      "[main_logic_test] Running in NO-IMU VIRTUAL mode (virtual Y/P/R = {:+.1f}/{:+.1f}/{:+.1f} deg).",
      opts.virtual_yaw_deg, opts.virtual_pitch_deg, opts.virtual_roll_deg);
  }

  const bool live_send_active = opts.send && (gimbal != nullptr);
  if (opts.send && !gimbal) {
    tools::logger()->warn(
      "[main_logic_test] --send requested, but no physical gimbal serial is connected; staying in DRY-RUN.");
  }

  // Prepare input source (offline video vs live hardware camera)
  cv::VideoCapture video;
  std::ifstream imu_txt;
  std::unique_ptr<io::Camera> camera;
  if (offline_mode) {
    video.open(opts.video_path);
    if (!video.isOpened()) {
      throw std::runtime_error("Cannot open video file: " + opts.video_path);
    }
    if (!opts.imu_txt_path.empty()) {
      imu_txt.open(opts.imu_txt_path);
      if (!imu_txt.is_open()) {
        throw std::runtime_error("Cannot open IMU txt file: " + opts.imu_txt_path);
      }
    }
  } else {
    camera = std::make_unique<io::Camera>(effective_config_path);
  }

  // Shared state for 100 Hz planner thread in live camera mode
  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);
  std::mutex plan_mutex;
  auto_aim::Plan shared_plan{false};
  Eigen::Vector4d shared_aim_xyza = Eigen::Vector4d::Zero();
  double shared_plan_ms = 0.0;
  double shared_plan_hz = 0.0;
  double shared_bullet_speed = default_bullet_speed;
  std::array<uint8_t, 44> shared_frame44 =
    io::encode_vision_to_gimbal_frame(yaml, false, false, 0, 0, 0, 0, 0, 0);

  std::atomic<bool> quit{false};
  std::thread plan_thread;
  if (!offline_mode) {
    plan_thread = std::thread([&]() {
      const auto thread_start = std::chrono::steady_clock::now();
      auto next_tick = thread_start;
      uint64_t ticks = 0;
      while (!quit) {
        const auto target_opt = target_queue.front();
        double bs = default_bullet_speed;
        if (!opts.bullet_speed_override.has_value() && gimbal) {
          const auto gs = gimbal->state();
          if (std::isfinite(gs.bullet_speed) && gs.bullet_speed > 1.0f) {
            bs = gs.bullet_speed;
          }
        }

        const auto t_p0 = std::chrono::steady_clock::now();
        const auto plan = planner.plan(target_opt, bs);
        const Eigen::Vector4d aim_xyza = planner.debug_xyza;
        const double plan_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_p0).count();

        const bool wire_fire = live_send_active ? false : plan.fire;
        const auto encoded = io::encode_vision_to_gimbal_frame(
          yaml, plan.control, wire_fire, plan.yaw, plan.yaw_vel, plan.yaw_acc,
          plan.pitch, plan.pitch_vel, plan.pitch_acc);

        if (live_send_active) {
          // Force fire=false on physical wire for safety
          gimbal->send(
            plan.control, false, plan.yaw, plan.yaw_vel, plan.yaw_acc,
            plan.pitch, plan.pitch_vel, plan.pitch_acc);
        }

        ++ticks;
        const double elapsed_s = std::max(
          1e-3,
          std::chrono::duration<double>(std::chrono::steady_clock::now() - thread_start).count());
        {
          std::lock_guard<std::mutex> lock(plan_mutex);
          shared_plan = plan;
          shared_aim_xyza = aim_xyza;
          shared_plan_ms = plan_ms;
          shared_plan_hz = ticks / elapsed_s;
          shared_bullet_speed = bs;
          shared_frame44 = encoded;
        }

        next_tick += 10ms;
        const auto now = std::chrono::steady_clock::now();
        if (next_tick > now) {
          std::this_thread::sleep_until(next_tick);
        } else {
          next_tick = now;
        }
      }
    });
  }

  tools::Exiter exiter;
  bool window_created = false;
  const auto run_started = std::chrono::steady_clock::now();
  const auto offline_t0 = run_started;
  auto last_frame_wall = run_started;
  double smoothed_fps = 0.0;

  uint64_t total_frames = 0;
  uint64_t detected_frames = 0;
  uint64_t tracking_frames = 0;
  uint64_t control_frames = 0;
  uint64_t fire_frames = 0;
  int tracking_streak = 0;
  double sum_yolo_ms = 0.0;
  double sum_tracker_ms = 0.0;
  double sum_planner_ms = 0.0;

  cv::Mat best_snapshot;
  int best_snapshot_score = -1;

  auto save_snapshot_file = [&](const cv::Mat & img_to_save, const char * trigger) {
    if (opts.save_snapshot_path.empty() || img_to_save.empty()) return;
    const std::filesystem::path snap_path(opts.save_snapshot_path);
    if (snap_path.has_parent_path()) {
      std::filesystem::create_directories(snap_path.parent_path());
    }
    if (!cv::imwrite(snap_path.string(), img_to_save)) {
      throw std::runtime_error("Failed to write snapshot PNG: " + snap_path.string());
    }
    const auto sz = std::filesystem::file_size(snap_path);
    if (sz == 0) {
      throw std::runtime_error("Snapshot PNG is empty: " + snap_path.string());
    }
    tools::logger()->info(
      "[main_logic_test] Saved snapshot ({}, {}x{}, {} bytes) -> {}",
      trigger, img_to_save.cols, img_to_save.rows, sz, snap_path.string());
  };

  struct PendingFrameMeta
  {
    Eigen::Quaterniond q;
    std::string imu_status;
    bool use_live_gimbal = false;
  };
  std::queue<PendingFrameMeta> pending_meta;
  uint64_t submitted_frames = 0;
  bool user_quit = false;

  auto consume_frame = [&](const cv::Mat & frame_img,
                           std::chrono::steady_clock::time_point frame_ts,
                           const PendingFrameMeta & meta,
                           std::vector<auto_aim::Armor> & armors,
                           double yolo_ms) -> bool {
    Eigen::Quaterniond q = meta.q;
    std::string imu_status_str = meta.imu_status;
    if (meta.use_live_gimbal && gimbal) {
      try {
        q = gimbal->q(frame_ts);
      } catch (const std::exception &) {
        const auto [lq, lt] = gimbal->latest_pose();
        q = (lt != std::chrono::steady_clock::time_point{}) ? lq : q_virtual;
        imu_status_str = "SERIAL LIVE (POSE FALLBACK)";
      }
    }

    const auto wall_now = std::chrono::steady_clock::now();
    const double wall_dt = std::chrono::duration<double>(wall_now - last_frame_wall).count();
    last_frame_wall = wall_now;
    if (total_frames > 0 && wall_dt > 1e-5) {
      const double inst_fps = 1.0 / wall_dt;
      smoothed_fps = (smoothed_fps <= 0.0) ? inst_fps : (0.85 * smoothed_fps + 0.15 * inst_fps);
    }

    solver.set_R_gimbal2world(q);

    // Backup raw unfiltered detections before Tracker filters by enemy_color
    const auto detected_armors = armors;

    // Adaptive enemy color selection when Tracker is lost
    if (opts.enemy_color == "auto" && tracker.state() == "lost" && !detected_armors.empty()) {
      const auto_aim::Armor * best_rb = nullptr;
      for (const auto & a : detected_armors) {
        if (a.color != auto_aim::Color::red && a.color != auto_aim::Color::blue) continue;
        if (!best_rb ||
            std::make_tuple(a.priority, -a.confidence) <
              std::make_tuple(best_rb->priority, -best_rb->confidence)) {
          best_rb = &a;
        }
      }
      if (best_rb && best_rb->color != tracker.enemy_color()) {
        tracker.set_enemy_color(best_rb->color);
        tools::logger()->info(
          "[main_logic_test] Auto-adapted enemy_color -> {}", color_to_str(best_rb->color));
      }
    }

    const auto t_tr0 = std::chrono::steady_clock::now();
    auto target = tracker.track(armors, frame_ts);
    const auto t_tr1 = std::chrono::steady_clock::now();
    const double tracker_ms = std::chrono::duration<double, std::milli>(t_tr1 - t_tr0).count();
    const size_t matched_count = armors.size();

    auto_aim::Plan plan_for_hud{false};
    Eigen::Vector4d aim_xyza_for_hud = Eigen::Vector4d::Zero();
    double planner_ms = 0.0;
    double planner_hz = 100.0;
    double bullet_speed_for_hud = default_bullet_speed;
    std::array<uint8_t, 44> frame44_for_hud{};

    if (offline_mode) {
      const auto t_pl0 = std::chrono::steady_clock::now();
      plan_for_hud = planner.plan_at(target, default_bullet_speed, frame_ts);
      const auto t_pl1 = std::chrono::steady_clock::now();
      planner_ms = std::chrono::duration<double, std::milli>(t_pl1 - t_pl0).count();
      aim_xyza_for_hud = planner.debug_xyza;
      const bool wire_fire = live_send_active ? false : plan_for_hud.fire;
      frame44_for_hud = io::encode_vision_to_gimbal_frame(
        yaml, plan_for_hud.control, wire_fire, plan_for_hud.yaw, plan_for_hud.yaw_vel,
        plan_for_hud.yaw_acc, plan_for_hud.pitch, plan_for_hud.pitch_vel,
        plan_for_hud.pitch_acc);
    } else {
      target_queue.push(target);
      {
        std::lock_guard<std::mutex> lock(plan_mutex);
        plan_for_hud = shared_plan;
        aim_xyza_for_hud = shared_aim_xyza;
        planner_ms = shared_plan_ms;
        planner_hz = shared_plan_hz;
        bullet_speed_for_hud = shared_bullet_speed;
        frame44_for_hud = shared_frame44;
      }
      // If target just appeared before 100Hz thread's next tick or just disappeared, keep HUD consistent
      if (!target.has_value() && plan_for_hud.control) {
        plan_for_hud = auto_aim::Plan{false};
        frame44_for_hud =
          io::encode_vision_to_gimbal_frame(yaml, false, false, 0, 0, 0, 0, 0, 0);
      } else if (target.has_value() && !plan_for_hud.control) {
        // Wait briefly (up to 12ms) on initial lock-on so HUD immediately shows live MPC output
        std::this_thread::sleep_for(11ms);
        std::lock_guard<std::mutex> lock(plan_mutex);
        plan_for_hud = shared_plan;
        aim_xyza_for_hud = shared_aim_xyza;
        planner_ms = shared_plan_ms;
        planner_hz = shared_plan_hz;
        bullet_speed_for_hud = shared_bullet_speed;
        frame44_for_hud = shared_frame44;
      }
    }

    const std::string tr_state = tracker.state();
    if (tr_state == "tracking") {
      ++tracking_frames;
      ++tracking_streak;
    } else {
      tracking_streak = 0;
    }
    if (!detected_armors.empty()) ++detected_frames;
    if (plan_for_hud.control) ++control_frames;
    if (plan_for_hud.fire) ++fire_frames;
    ++total_frames;
    sum_yolo_ms += yolo_ms;
    sum_tracker_ms += tracker_ms;
    sum_planner_ms += planner_ms;

    HudData hud;
    hud.imu_status = imu_status_str;
    hud.tx_status = live_send_active ? "LIVE SEND (FIRE MASKED->0 ON WIRE)"
                                     : "DRY-RUN (NO TX, PREVIEW PLAN)";
    hud.enemy_color_str =
      fmt::format("{} ({})", color_to_str(tracker.enemy_color()), opts.enemy_color);
    hud.protocol_name = protocol_name;
    hud.hud_pos = opts.hud_pos;
    hud.live_send_active = live_send_active;
    hud.uart_tx_degrees = uart_tx_degrees;
    hud.gimbal_ypr_deg = tools::eulers(q, 2, 1, 0) * kRadToDeg;
    hud.fps = smoothed_fps;
    hud.yolo_ms = yolo_ms;
    hud.tracker_ms = tracker_ms;
    hud.planner_ms = planner_ms;
    hud.planner_hz = planner_hz;
    hud.tracker_state = tr_state;
    hud.detected_count = detected_armors.size();
    hud.matched_count = matched_count;
    hud.target = target;
    hud.plan = plan_for_hud;
    hud.aim_xyza = aim_xyza_for_hud;
    hud.bullet_speed = bullet_speed_for_hud;
    hud.frame44 = frame44_for_hud;

    cv::Mat hud_img = render_hud_frame(frame_img, detected_armors, solver, hud);

    // Update best snapshot candidate (prefer settled tracking + active control + visible armor)
    if (!opts.save_snapshot_path.empty()) {
      int score = 1;
      if (!detected_armors.empty()) score = 10;
      if (target.has_value()) score = 20;
      if (plan_for_hud.control) score = 40;
      if (tr_state == "tracking" && plan_for_hud.control && !detected_armors.empty()) {
        score = 100 + std::min(tracking_streak, 30) + (plan_for_hud.fire ? 5 : 0);
      }
      if (score >= best_snapshot_score) {
        best_snapshot_score = score;
        best_snapshot = hud_img.clone();
      }
    }

    if (!opts.headless) {
      if (!window_created) {
        cv::namedWindow("main_logic_test", cv::WINDOW_NORMAL);
        cv::resizeWindow("main_logic_test", hud_img.cols, hud_img.rows);
        window_created = true;
      }
      cv::imshow("main_logic_test", hud_img);
      const int key = cv::waitKey(offline_mode ? 15 : 1) & 0xFF;
      if (key == 'q' || key == 27) {
        user_quit = true;
        return false;
      }
      if (key == 's' && !opts.save_snapshot_path.empty()) {
        save_snapshot_file(hud_img, "manual-key-s");
      }
    }
    return true;
  };

  try {
    while (!exiter.exit()) {
      const auto loop_now = std::chrono::steady_clock::now();
      if (opts.duration_s > 0.0 &&
          std::chrono::duration<double>(loop_now - run_started).count() >= opts.duration_s) {
        break;
      }

      cv::Mat img;
      std::chrono::steady_clock::time_point frame_ts;
      PendingFrameMeta meta{q_virtual, virtual_imu ? "NO-IMU VIRTUAL" : "SERIAL LIVE", false};

      if (offline_mode) {
        if (!video.read(img) || img.empty()) break;
        if (imu_txt.is_open()) {
          double t_sec = 0.0, w = 1.0, x = 0.0, y = 0.0, z = 0.0;
          if (!(imu_txt >> t_sec >> w >> x >> y >> z)) break;
          frame_ts = offline_t0 + std::chrono::microseconds(static_cast<int64_t>(t_sec * 1e6));
          meta.q = Eigen::Quaterniond(w, x, y, z).normalized();
          meta.imu_status = "NO-IMU VIRTUAL (IMU-TXT)";
        } else {
          const double fps_cfg = std::max(1.0, video.get(cv::CAP_PROP_FPS));
          frame_ts = offline_t0 + std::chrono::microseconds(
                                    static_cast<int64_t>((submitted_frames / fps_cfg) * 1e6));
        }
      } else {
        camera->read(img, frame_ts);
        if (img.empty()) continue;
        meta.use_live_gimbal = (gimbal != nullptr);
      }

      if (async_infer) {
        if (yolo.submit_async(img, frame_ts, static_cast<int>(submitted_frames))) {
          pending_meta.push(std::move(meta));
          ++submitted_frames;
        }
        if (yolo.async_pending() < 2) continue;
        auto res = yolo.pop_async();
        auto popped_meta = std::move(pending_meta.front());
        pending_meta.pop();
        if (res && !consume_frame(res->img, res->timestamp, popped_meta, res->armors, res->yolo_ms)) {
          break;
        }
      } else {
        const auto t_y0 = std::chrono::steady_clock::now();
        auto armors = yolo.detect(img, static_cast<int>(submitted_frames++));
        const auto t_y1 = std::chrono::steady_clock::now();
        const double yolo_ms = std::chrono::duration<double, std::milli>(t_y1 - t_y0).count();
        if (!consume_frame(img, frame_ts, meta, armors, yolo_ms)) {
          break;
        }
      }
    }

    if (async_infer && !user_quit && !exiter.exit()) {
      while (yolo.async_pending() > 0 && !pending_meta.empty()) {
        auto res = yolo.pop_async();
        auto popped_meta = std::move(pending_meta.front());
        pending_meta.pop();
        if (res && !consume_frame(res->img, res->timestamp, popped_meta, res->armors, res->yolo_ms)) {
          break;
        }
      }
    } else if (async_infer) {
      yolo.reset_async();
    }
  } catch (...) {
    quit = true;
    if (plan_thread.joinable()) plan_thread.join();
    if (live_send_active && gimbal) {
      try {
        gimbal->send(false, false, 0, 0, 0, 0, 0, 0);
      } catch (...) {
      }
    }
    if (window_created) cv::destroyAllWindows();
    throw;
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  if (live_send_active && gimbal) {
    gimbal->send(false, false, 0, 0, 0, 0, 0, 0);
  }
  if (window_created) cv::destroyAllWindows();

  if (!opts.save_snapshot_path.empty()) {
    if (best_snapshot.empty()) {
      throw std::runtime_error("No frames captured to save snapshot");
    }
    save_snapshot_file(best_snapshot, "best-frame-auto");
  }

  const double total_elapsed = std::max(
    1e-6, std::chrono::duration<double>(std::chrono::steady_clock::now() - run_started).count());
  const double denom = static_cast<double>(std::max<uint64_t>(1, total_frames));
  tools::logger()->info(
    "[main_logic_test summary] frames={} ({:.1f} FPS, {:.2f}s) | detected={} tracking={} "
    "control={} fire={} | mean YOLO={:.2f}ms Tracker={:.2f}ms Planner={:.2f}ms | imu='{}' tx='{}'",
    total_frames, total_frames / total_elapsed, total_elapsed, detected_frames, tracking_frames,
    control_frames, fire_frames, sum_yolo_ms / denom, sum_tracker_ms / denom,
    sum_planner_ms / denom, virtual_imu ? "NO-IMU VIRTUAL" : "SERIAL LIVE",
    live_send_active ? "LIVE SEND" : "DRY-RUN");

  if (opts.self_test) {
    if (total_frames == 0 || detected_frames == 0 || tracking_frames == 0 || control_frames == 0) {
      tools::logger()->error(
        "[MAIN LOGIC SELF-CHECK] FAIL — pipeline did not complete full detect->track->plan loop "
        "(frames={}, detected={}, tracking={}, control={})",
        total_frames, detected_frames, tracking_frames, control_frames);
      return 1;
    }
    tools::logger()->info(
      "[MAIN LOGIC SELF-CHECK] PASS — YOLO->Solver->Tracker(EKF)->Planner(TinyMPC)->44B verified "
      "(frames={}, detected={}, tracking={}, control={})",
      total_frames, detected_frames, tracking_frames, control_frames);
    return 0;
  }

  return total_frames > 0 ? 0 : 1;
}
catch (const std::exception & e)
{
  tools::logger()->error("[main_logic_test] {}", e.what());
  return 1;
}
