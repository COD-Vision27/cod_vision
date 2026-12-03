/**
 * @file tracking_test.cpp
 * @brief 实车双自检门禁前置 + 硬件级死锁禁发射纯跟踪测试程序（Tracking-Only Validator）。
 *
 * 【设计目标】
 * 面向实机上车联调：在正式开启开火权限前，严格在“两项前置自检全部通过”的条件下，
 * 仅测试机器人云台对装甲板目标的实时闭环跟踪能力（100% 禁止发射）。
 *
 * 【双自检前置门禁（Pre-flight Dual Gate）】
 * 1. Gate 1 — 云台串口通信实机自检：
 *    以只读模式打开云台串口（期间零字节发送），在设定门限时间内核验：
 *    - 收到足够数量的合法 44 字节 `SP...0x0D` 上行帧；
 *    - 最新姿态新鲜度 <= 200 ms，四元数单位范数与欧拉角有限合法。
 * 2. Gate 2 — 同济项目主逻辑与相机链路自检：
 *    - 打开相机连续采集真实图像帧，运行 YOLO 检测 + Solver 姿态注入 + Tracker 11维 EKF 更新；
 *    - 注入标准运动目标探针驱动双轴 TinyMPC `Planner::plan()` 求解与 44B 下行帧编码，
 *      校验求解器数值有限（`Plan::finite()`）且编码帧格式合法。
 * -> 任一门禁未通过，程序立即中止并输出故障原因，全程不向云台发送任何控制帧。
 *
 * 【纯跟踪不发射多层死锁保护（Hard No-Fire Lock）】
 * - 代码级常量死锁：不提供任何开启发射的命令行选项，`gimbal.send(...)` 与 44B 编码的 `fire`
 *   参数恒定写死为 `false`；
 * - 字节级运行时不变量断言：每周期校验下行 44B 帧 `mode` 字节（偏移 2）必为 `0`（停控）或 `1`
 *   （跟随不开火），一旦出现 `mode == 2` 立即触发异常停机；
 * - 过期失联看门狗：视觉目标年龄 > 250 ms 或云台姿态年龄 > 200 ms 时自动切回 `mode=0` 零帧；
 * - 退出释放保护：正常结束、按键 `q`/`ESC`、`Ctrl+C` 或异常退出时均主动下发全零停控帧。
 */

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
#include <memory>
#include <mutex>
#include <opencv2/opencv.hpp>
#include <optional>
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
constexpr double kMaxTargetAgeMs = 250.0;
constexpr double kMaxPoseAgeMs = 200.0;

struct Options
{
  std::string config_path = "configs/standard3.local.yaml";
  bool config_explicit = false;
  std::string enemy_color = "auto";  // auto | red | blue | config
  std::string video_path;            // 仅供离线/自检回放使用
  std::string save_snapshot_path;
  std::string hud_pos = "top-left";
  double gate_timeout_s = 1.5;
  double duration_s = 0.0;
  bool headless = false;
  bool dry_run = false;
  bool self_test = false;
  bool help = false;
};

void print_usage(const char * prog)
{
  std::cout
    << "Usage: " << prog << " [<config-path=configs/standard3.local.yaml>] [options]\n\n"
    << "Real-robot tracking-only validator gated by dual pre-flight self-checks:\n"
    << "  [Gate 1] Live Gimbal 44-byte serial communication & pose freshness check\n"
    << "  [Gate 2] Tongji main vision-planning pipeline (Camera + YOLO + PnP + EKF + TinyMPC)\n"
    << "Firing is HARD-LOCKED OFF in code (fire=false, wire mode <= 1 unconditionally).\n\n"
    << "Options:\n"
    << "  -h, --help                     Show this help message and exit\n"
    << "  --enemy-color=<mode>           auto | red | blue | config (default: auto)\n"
    << "  --gate-timeout=<seconds>       Gate 1 serial RX check window in seconds (default: 1.5)\n"
    << "  --duration=<seconds>           Tracking duration in seconds (0 = until q/ESC/Ctrl+C)\n"
    << "  --headless                     Disable OpenCV visualization window\n"
    << "  --dry-run                      Pass both gates & compute tracking, but do not write TX\n"
    << "  --hud-pos=<pos>                top-left | top-right | bottom-left (default: top-left)\n"
    << "  --save-snapshot=<png_path>     Save annotated tracking HUD snapshot PNG\n"
    << "  --self-test                    Run automated PTY + demo video dual-gate & no-fire self-test\n";
}

bool parse_double_arg(const std::string & val, const std::string & name, double & out)
{
  try {
    size_t idx = 0;
    out = std::stod(val, &idx);
    if (idx != val.size() || !std::isfinite(out)) throw std::invalid_argument("non-finite");
    return true;
  } catch (...) {
    tools::logger()->error("[tracking_test] Invalid numeric value for {}: '{}'", name, val);
    return false;
  }
}

bool parse_cli(int argc, char * argv[], Options & opts)
{
  for (int i = 1; i < argc; ++i) {
    std::string arg = argv[i];
    if (arg == "-h" || arg == "--help" || arg == "-?" || arg == "--usage") {
      opts.help = true;
      return true;
    }
    if (arg == "--headless") {
      opts.headless = true;
      continue;
    }
    if (arg == "--dry-run") {
      opts.dry_run = true;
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
          tools::logger()->error("[tracking_test] Missing value after {}", prefix);
          throw std::invalid_argument("missing value");
        }
        value_out = argv[++i];
        return true;
      }
      return false;
    };

    std::string val;
    try {
      if (consume_value("--enemy-color", val)) {
        opts.enemy_color = val;
        continue;
      }
      if (consume_value("--gate-timeout", val)) {
        if (!parse_double_arg(val, "--gate-timeout", opts.gate_timeout_s) ||
            opts.gate_timeout_s <= 0.1) {
          tools::logger()->error("[tracking_test] --gate-timeout must be > 0.1");
          return false;
        }
        continue;
      }
      if (consume_value("--duration", val)) {
        if (!parse_double_arg(val, "--duration", opts.duration_s) || opts.duration_s < 0.0) {
          tools::logger()->error("[tracking_test] --duration must be >= 0");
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
      if (consume_value("--video", val)) {
        opts.video_path = val;
        continue;
      }
    } catch (const std::invalid_argument &) {
      return false;
    }

    if (!arg.empty() && arg[0] == '-') {
      tools::logger()->error("[tracking_test] Unknown option: {}", arg);
      return false;
    }
    if (!opts.config_explicit) {
      opts.config_path = arg;
      opts.config_explicit = true;
    } else {
      tools::logger()->error("[tracking_test] Unexpected extra argument: {}", arg);
      return false;
    }
  }

  if (opts.enemy_color != "auto" && opts.enemy_color != "red" &&
      opts.enemy_color != "blue" && opts.enemy_color != "config") {
    tools::logger()->error("[tracking_test] --enemy-color must be auto, red, blue, or config");
    return false;
  }
  if (opts.hud_pos != "top-left" && opts.hud_pos != "top-right" &&
      opts.hud_pos != "bottom-left") {
    tools::logger()->error("[tracking_test] --hud-pos must be top-left, top-right, or bottom-left");
    return false;
  }
  return true;
}

double wrap_rad_pi(double a)
{
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}

double percentile_sorted(const std::vector<double> & sorted_vals, double p)
{
  if (sorted_vals.empty()) return 0.0;
  const double idx = std::clamp(p, 0.0, 1.0) * static_cast<double>(sorted_vals.size() - 1);
  const size_t lo = static_cast<size_t>(std::floor(idx));
  const size_t hi = static_cast<size_t>(std::ceil(idx));
  const double frac = idx - static_cast<double>(lo);
  return sorted_vals[lo] * (1.0 - frac) + sorted_vals[hi] * frac;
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

struct TimedTarget
{
  std::optional<auto_aim::Target> target;
  std::chrono::steady_clock::time_point timestamp{};
};

struct TrackingHud
{
  std::string hud_pos = "top-left";
  std::string enemy_color_str;
  bool dry_run = false;
  double fps = 0.0;
  double yolo_ms = 0.0;
  double planner_ms = 0.0;
  double planner_hz = 0.0;
  double pose_age_ms = 0.0;
  Eigen::Vector3d gimbal_ypr_deg = Eigen::Vector3d::Zero();
  std::string tracker_state = "lost";
  size_t detected_count = 0;
  std::optional<auto_aim::Target> target;
  auto_aim::Plan plan{false};
  bool active_control_sent = false;
  Eigen::Vector4d aim_xyza = Eigen::Vector4d::Zero();
  double yaw_err_deg = 0.0;
  double pitch_err_deg = 0.0;
  std::array<uint8_t, 44> frame44{};
};

cv::Mat render_tracking_hud(
  const cv::Mat & raw_img, const std::vector<auto_aim::Armor> & detected_armors,
  const auto_aim::Solver & solver, const TrackingHud & hud)
{
  cv::Mat canvas = raw_img.clone();

  // 绘制图像光学中心基准十字（青色）
  const cv::Point img_center(canvas.cols / 2, canvas.rows / 2);
  cv::drawMarker(
    canvas, img_center, cv::Scalar(255, 220, 80), cv::MARKER_TILTED_CROSS, 20, 1, cv::LINE_AA);

  // 1. 原始检测装甲板框
  for (const auto & armor : detected_armors) {
    const cv::Scalar det_color =
      (armor.color == auto_aim::Color::red)
        ? cv::Scalar(0, 140, 255)
        : (armor.color == auto_aim::Color::blue ? cv::Scalar(255, 200, 0)
                                                : cv::Scalar(180, 180, 180));
    if (armor.points.size() == 4) {
      tools::draw_points(canvas, armor.points, det_color, 2);
      const std::string tag = fmt::format(
        "{} {} {:.2f}", auto_aim::COLORS[armor.color], auto_aim::ARMOR_NAMES[armor.name],
        armor.confidence);
      const cv::Point pos(
        std::clamp(static_cast<int>(armor.points[0].x), 8, std::max(8, canvas.cols - 200)),
        std::clamp(static_cast<int>(armor.points[0].y) - 8, 22, std::max(22, canvas.rows - 10)));
      cv::putText(canvas, tag, pos, cv::FONT_HERSHEY_SIMPLEX, 0.55, {0, 0, 0}, 3, cv::LINE_AA);
      cv::putText(canvas, tag, pos, cv::FONT_HERSHEY_SIMPLEX, 0.55, det_color, 1, cv::LINE_AA);
    }
  }

  // 2. EKF 整车四装甲板重投影（绿色）与 TinyMPC 跟踪目标重投影（红色）
  if (hud.target.has_value()) {
    for (const Eigen::Vector4d & xyza : hud.target->armor_xyza_list()) {
      const auto pts = solver.reproject_armor(
        xyza.head<3>(), xyza[3], hud.target->armor_type, hud.target->name);
      if (pts.size() == 4) tools::draw_points(canvas, pts, {0, 255, 0}, 2);
    }
    if (hud.plan.control) {
      const auto aim_pts = solver.reproject_armor(
        hud.aim_xyza.head<3>(), hud.aim_xyza[3], hud.target->armor_type, hud.target->name);
      if (aim_pts.size() == 4) {
        tools::draw_points(canvas, aim_pts, {0, 0, 255}, 2);
        cv::Point2f c(0.f, 0.f);
        for (const auto & p : aim_pts) c += p;
        c *= 0.25f;
        const cv::Point aim_pt(
          static_cast<int>(std::round(c.x)), static_cast<int>(std::round(c.y)));
        cv::drawMarker(canvas, aim_pt, {0, 0, 255}, cv::MARKER_CROSS, 28, 2, cv::LINE_AA);
      }
    }
  }

  // 3. 半透明跟踪诊断 HUD 面板
  struct Line
  {
    std::string text;
    cv::Scalar color;
  };
  const cv::Scalar col_white(240, 245, 250);
  const cv::Scalar col_green(100, 255, 120);
  const cv::Scalar col_cyan(255, 230, 120);
  const cv::Scalar col_yellow(80, 220, 255);

  std::vector<Line> lines;
  lines.push_back(
    {"PREFLIGHT: Gate1(Gimbal)=PASS | Gate2(MainLogic)=PASS", col_green});
  lines.push_back(
    {fmt::format(
       "SAFETY   : {} | FIRE HARD-LOCKED OFF (wire_mode={})",
       hud.dry_run ? "DRY-RUN (NO TX)" : "LIVE TRACK-ONLY TX", hud.frame44[2]),
     col_cyan});
  lines.push_back(
    {fmt::format(
       "Gimbal   : Y/P/R {:+.2f}/{:+.2f}/{:+.2f} deg | pose_age {:.1f}ms | Enemy: {}",
       hud.gimbal_ypr_deg[0], hud.gimbal_ypr_deg[1], hud.gimbal_ypr_deg[2], hud.pose_age_ms,
       hud.enemy_color_str),
     col_white});
  lines.push_back(
    {fmt::format(
       "Timing   : FPS {:.1f} | YOLO {:.2f}ms | Plan {:.2f}ms ({:.1f}Hz) | State: [{}]",
       hud.fps, hud.yolo_ms, hud.planner_ms, hud.planner_hz, hud.tracker_state),
     hud.tracker_state == "tracking" ? col_green : col_yellow});

  if (hud.target.has_value() && hud.plan.control) {
    const double dist = hud.target->closest_armor().head<3>().norm();
    lines.push_back(
      {fmt::format(
         "TrackCmd : dist={:.2f}m | Plan Y/P {:+.2f}/{:+.2f} deg | Err Y/P {:+.2f}/{:+.2f} deg",
         dist, hud.plan.yaw * kRadToDeg, hud.plan.pitch * kRadToDeg, hud.yaw_err_deg,
         hud.pitch_err_deg),
       hud.active_control_sent ? col_green : col_yellow});
  } else {
    lines.push_back({"TrackCmd : IDLE (sending safe zero frame, control=0, fire=0)", col_white});
  }
  lines.push_back(
    {fmt::format("TX[00..21]: {}", format_hex_range(hud.frame44, 0, 22)), col_yellow});
  lines.push_back(
    {fmt::format("TX[22..43]: {}", format_hex_range(hud.frame44, 22, 44)), col_yellow});

  const double scale = canvas.cols < 960 ? 0.42 : 0.50;
  const int line_h = canvas.cols < 960 ? 18 : 22;
  const int pad = 10;
  int max_w = 0;
  for (const auto & l : lines) {
    int base = 0;
    max_w = std::max(
      max_w, cv::getTextSize(l.text, cv::FONT_HERSHEY_SIMPLEX, scale, 1, &base).width);
  }
  const int box_w = std::min(canvas.cols - 20, max_w + pad * 2 + 6);
  const int box_h = std::min(canvas.rows - 20, static_cast<int>(lines.size()) * line_h + pad * 2);
  const int box_x = (hud.hud_pos == "top-right") ? std::max(10, canvas.cols - box_w - 10) : 10;
  const int box_y = (hud.hud_pos == "bottom-left") ? std::max(10, canvas.rows - box_h - 10) : 10;

  if (box_w > 40 && box_h > 40) {
    const cv::Rect rect(box_x, box_y, box_w, box_h);
    cv::Mat roi = canvas(rect);
    cv::Mat dark(roi.size(), roi.type(), cv::Scalar(18, 22, 28));
    cv::addWeighted(dark, 0.74, roi, 0.26, 0.0, roi);
    cv::rectangle(canvas, rect, cv::Scalar(90, 130, 110), 1, cv::LINE_AA);
    for (size_t i = 0; i < lines.size(); ++i) {
      const int y = box_y + pad + static_cast<int>((i + 1) * line_h) - 5;
      if (y >= box_y + box_h - 2) break;
      cv::putText(
        canvas, lines[i].text, {box_x + pad, y}, cv::FONT_HERSHEY_SIMPLEX, scale,
        lines[i].color, 1, cv::LINE_AA);
    }
  }
  return canvas;
}

int execute_tracking_session(const Options & opts)
{
  if (!std::filesystem::exists(opts.config_path)) {
    tools::logger()->error(
      "[tracking_test] Config '{}' not found (run ./scripts/bootstrap_target.sh or pass a YAML path).",
      opts.config_path);
    return 1;
  }

  const YAML::Node yaml = YAML::LoadFile(opts.config_path);
  const double default_bullet_speed =
    yaml["uart_bullet_speed"] ? yaml["uart_bullet_speed"].as<double>() : 22.0;

  // ============================================================================
  // [Gate 1/2] 云台串口通信实机自检（全程只读 0 字节下发）
  // ============================================================================
  tools::logger()->info(
    "[Gate 1/2] Starting live Gimbal 44-byte serial communication check (window={:.2f}s)...",
    opts.gate_timeout_s);

  std::unique_ptr<io::Gimbal> gimbal;
  try {
    gimbal = std::make_unique<io::Gimbal>(opts.config_path, false);
  } catch (const std::exception & e) {
    tools::logger()->error(
      "[GATE 1 FAIL] Cannot open Gimbal serial port from '{}': {}", opts.config_path, e.what());
    tools::logger()->info(
      "  Hint: Run './scripts/sp_run.sh gimbal_serial_test {}' to inspect ports & cabling.",
      opts.config_path);
    return 2;
  }

  const uint64_t min_gate_rx =
    static_cast<uint64_t>(std::max(5.0, std::floor(opts.gate_timeout_s * 10.0)));
  const auto gate1_deadline =
    std::chrono::steady_clock::now() +
    std::chrono::duration_cast<std::chrono::steady_clock::duration>(
      std::chrono::duration<double>(opts.gate_timeout_s));
  while (std::chrono::steady_clock::now() < gate1_deadline) {
    if (gimbal->communication_stats().rx_frames >= min_gate_rx) break;
    std::this_thread::sleep_for(10ms);
  }

  const auto gate1_stats = gimbal->communication_stats();
  const auto [gate1_q, gate1_pose_t] = gimbal->latest_pose();
  const double gate1_age_ms =
    gate1_pose_t != std::chrono::steady_clock::time_point{}
      ? std::chrono::duration<double, std::milli>(
          std::chrono::steady_clock::now() - gate1_pose_t)
          .count()
      : 1e9;
  if (gate1_stats.rx_frames < min_gate_rx || gate1_age_ms > kMaxPoseAgeMs ||
      !gate1_q.coeffs().allFinite() || std::abs(gate1_q.norm() - 1.0) > 0.02) {
    tools::logger()->error(
      "[GATE 1 FAIL] Gimbal communication unhealthy: rx_frames={} (need >= {}), pose_age={:.1f}ms, "
      "bad_tails={}, q_norm={:.4f}. Tracking aborted with 0 TX bytes.",
      gate1_stats.rx_frames, min_gate_rx, gate1_age_ms, gate1_stats.rx_bad_tails, gate1_q.norm());
    return 2;
  }
  const Eigen::Vector3d gate1_ypr = tools::eulers(gate1_q, 2, 1, 0) * kRadToDeg;
  tools::logger()->info(
    "[GATE 1 PASS] Gimbal serial online: rx_frames={} bad_tails={} pose_age={:.1f}ms "
    "Y/P/R={:+.2f}/{:+.2f}/{:+.2f} deg (TX=0 bytes)",
    gate1_stats.rx_frames, gate1_stats.rx_bad_tails, gate1_age_ms,
    gate1_ypr[0], gate1_ypr[1], gate1_ypr[2]);

  // ============================================================================
  // [Gate 2/2] 同济主逻辑与相机链路自检（Camera + YOLO + PnP + EKF + TinyMPC + 44B）
  // ============================================================================
  tools::logger()->info(
    "[Gate 2/2] Verifying Tongji vision-planning pipeline & image source...");

  const bool offline_video = !opts.video_path.empty();
  cv::VideoCapture video;
  std::unique_ptr<io::Camera> camera;
  cv::Mat first_img;
  std::chrono::steady_clock::time_point first_ts;

  try {
    if (offline_video) {
      video.open(opts.video_path);
      if (!video.isOpened() || !video.read(first_img) || first_img.empty()) {
        throw std::runtime_error("Cannot read initial frame from video: " + opts.video_path);
      }
      first_ts = std::chrono::steady_clock::now();
    } else {
      camera = std::make_unique<io::Camera>(opts.config_path);
      camera->read(first_img, first_ts);
      if (first_img.empty()) {
        throw std::runtime_error("Hardware camera returned empty image");
      }
    }
  } catch (const std::exception & e) {
    tools::logger()->error("[GATE 2 FAIL] Camera/image stream check failed: {}", e.what());
    return 3;
  }

  std::unique_ptr<auto_aim::YOLO> yolo;
  std::unique_ptr<auto_aim::Solver> solver;
  std::unique_ptr<auto_aim::Tracker> tracker;
  std::unique_ptr<auto_aim::Planner> planner;

  try {
    yolo = std::make_unique<auto_aim::YOLO>(opts.config_path, false);
    solver = std::make_unique<auto_aim::Solver>(opts.config_path);
    tracker = std::make_unique<auto_aim::Tracker>(opts.config_path, *solver);
    planner = std::make_unique<auto_aim::Planner>(opts.config_path);

    // 1) 用真实首帧跑通 YOLO + Solver + Tracker
    solver->set_R_gimbal2world(gate1_q);
    auto gate_armors = yolo->detect(first_img);
    (void)tracker->track(gate_armors, first_ts);
    // 重置预检产生的临时 tracker 状态，保持正式闭环干净起点
    tracker = std::make_unique<auto_aim::Tracker>(opts.config_path, *solver);

    // 2) 用确定性运动目标探针校验 TinyMPC 双轴求解器与禁火 44B 编码器
    auto_aim::Target probe_target(2.5, 1.2, 0.26, 0.0);
    const auto probe_plan = planner->plan(probe_target, default_bullet_speed);
    if (!probe_plan.control || !probe_plan.finite()) {
      throw std::runtime_error("TinyMPC probe plan returned non-finite or inactive result");
    }
    const auto probe_frame = io::encode_vision_to_gimbal_frame(
      yaml, true, /*fire=*/false, probe_plan.yaw, probe_plan.yaw_vel, probe_plan.yaw_acc,
      probe_plan.pitch, probe_plan.pitch_vel, probe_plan.pitch_acc);
    if (probe_frame[0] != 'S' || probe_frame[1] != 'P' || probe_frame[2] != 1 ||
        probe_frame[43] != 0x0D) {
      throw std::runtime_error("44-byte track-only frame invariant check failed");
    }
  } catch (const std::exception & e) {
    tools::logger()->error("[GATE 2 FAIL] Tongji main-logic self-check failed: {}", e.what());
    return 3;
  }

  if (opts.enemy_color == "red") {
    tracker->set_enemy_color(auto_aim::Color::red);
  } else if (opts.enemy_color == "blue") {
    tracker->set_enemy_color(auto_aim::Color::blue);
  }

  tools::logger()->info(
    "[GATE 2 PASS] Camera ({}x{}) + YOLO + Solver + Tracker(EKF) + Planner(TinyMPC) verified.",
    first_img.cols, first_img.rows);
  tools::logger()->info(
    "[DUAL SELF-CHECK PASSED] Entering TRACKING-ONLY loop — FIRE IS HARD-LOCKED OFF (mode <= 1).");

  // ============================================================================
  // 阶段二：100 Hz 纯跟踪闭环控制（硬件级死锁 fire=false，绝不发射）
  // ============================================================================
  tools::ThreadSafeQueue<TimedTarget, true> target_queue(1);
  target_queue.push(TimedTarget{std::nullopt, std::chrono::steady_clock::time_point{}});

  std::mutex shared_mutex;
  auto_aim::Plan shared_plan{false};
  bool shared_active_sent = false;
  Eigen::Vector4d shared_aim_xyza = Eigen::Vector4d::Zero();
  double shared_plan_ms = 0.0;
  double shared_plan_hz = 0.0;
  std::array<uint8_t, 44> shared_frame44 =
    io::encode_vision_to_gimbal_frame(yaml, false, false, 0, 0, 0, 0, 0, 0);

  std::vector<double> abs_yaw_errs_deg;
  std::vector<double> abs_pitch_errs_deg;
  uint64_t active_track_ticks = 0;
  uint64_t fire_violation_count = 0;
  std::atomic<bool> quit{false};

  std::thread plan_thread([&]() {
    const auto t_start = std::chrono::steady_clock::now();
    auto next_tick = t_start;
    uint64_t ticks = 0;

    while (!quit) {
      const auto now = std::chrono::steady_clock::now();
      const TimedTarget timed_target = target_queue.front();
      const auto [live_q, live_pose_t] = gimbal->latest_pose();
      const auto gs = gimbal->state();
      const double bs =
        (std::isfinite(gs.bullet_speed) && gs.bullet_speed > 1.0f)
          ? static_cast<double>(gs.bullet_speed)
          : default_bullet_speed;

      const double target_age_ms =
        (timed_target.target.has_value() &&
         timed_target.timestamp != std::chrono::steady_clock::time_point{})
          ? std::chrono::duration<double, std::milli>(now - timed_target.timestamp).count()
          : 1e9;
      const double pose_age_ms =
        (live_pose_t != std::chrono::steady_clock::time_point{})
          ? std::chrono::duration<double, std::milli>(now - live_pose_t).count()
          : 1e9;

      const bool inputs_fresh =
        timed_target.target.has_value() && (target_age_ms <= kMaxTargetAgeMs) &&
        (pose_age_ms <= kMaxPoseAgeMs);

      const auto t_p0 = std::chrono::steady_clock::now();
      auto_aim::Plan plan =
        inputs_fresh ? planner->plan(timed_target.target, bs) : auto_aim::Plan{false};
      const Eigen::Vector4d aim_xyza = planner->debug_xyza;
      const double plan_ms =
        std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_p0).count();

      const bool allow_control = inputs_fresh && plan.control && plan.finite();
      const float send_yaw = allow_control ? plan.yaw : 0.0f;
      const float send_yaw_vel = allow_control ? plan.yaw_vel : 0.0f;
      const float send_yaw_acc = allow_control ? plan.yaw_acc : 0.0f;
      const float send_pitch = allow_control ? plan.pitch : 0.0f;
      const float send_pitch_vel = allow_control ? plan.pitch_vel : 0.0f;
      const float send_pitch_acc = allow_control ? plan.pitch_acc : 0.0f;

      // 死锁禁发射：fire 永远传 false，且运行时强校验 mode 字节绝不为 2
      constexpr bool kHardLockedNoFire = false;
      const auto encoded = io::encode_vision_to_gimbal_frame(
        yaml, allow_control, kHardLockedNoFire, send_yaw, send_yaw_vel, send_yaw_acc,
        send_pitch, send_pitch_vel, send_pitch_acc);
      if (encoded[2] == 2) {
        ++fire_violation_count;
        quit = true;
        break;
      }

      if (!opts.dry_run) {
        gimbal->send(
          allow_control, kHardLockedNoFire, send_yaw, send_yaw_vel, send_yaw_acc,
          send_pitch, send_pitch_vel, send_pitch_acc);
      }

      const Eigen::Vector3d live_ypr = tools::eulers(live_q, 2, 1, 0);
      ++ticks;
      const double elapsed_s = std::max(
        1e-3, std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count());
      {
        std::lock_guard<std::mutex> lock(shared_mutex);
        shared_plan = plan;
        shared_active_sent = allow_control;
        shared_aim_xyza = aim_xyza;
        shared_plan_ms = plan_ms;
        shared_plan_hz = ticks / elapsed_s;
        shared_frame44 = encoded;
        if (allow_control) {
          ++active_track_ticks;
          abs_yaw_errs_deg.push_back(std::abs(wrap_rad_pi(plan.yaw - live_ypr[0])) * kRadToDeg);
          abs_pitch_errs_deg.push_back(
            std::abs(wrap_rad_pi(plan.pitch - live_ypr[1])) * kRadToDeg);
        }
      }

      next_tick += 10ms;
      const auto after = std::chrono::steady_clock::now();
      if (next_tick > after) {
        std::this_thread::sleep_until(next_tick);
      } else {
        next_tick = after;
      }
    }
  });

  tools::Exiter exiter;
  bool window_created = false;
  const auto loop_started = std::chrono::steady_clock::now();
  auto last_wall = loop_started;
  double smoothed_fps = 0.0;
  uint64_t total_frames = 0;
  uint64_t detected_frames = 0;
  uint64_t tracking_frames = 0;
  cv::Mat best_snapshot;
  int best_score = -1;

  const bool async_infer = yaml["async_infer"].as<bool>(true);
  uint64_t submitted_frames = 0;
  bool user_quit = false;

  auto consume_frame = [&](const cv::Mat & frame_img,
                           std::chrono::steady_clock::time_point frame_ts,
                           std::vector<auto_aim::Armor> & armors,
                           double yolo_ms) -> bool {
    Eigen::Quaterniond q_img = gate1_q;
    try {
      q_img = gimbal->q(frame_ts);
    } catch (...) {
      const auto [lq, lt] = gimbal->latest_pose();
      if (lt != std::chrono::steady_clock::time_point{}) q_img = lq;
    }

    const auto wall_now = std::chrono::steady_clock::now();
    const double dt = std::chrono::duration<double>(wall_now - last_wall).count();
    last_wall = wall_now;
    if (total_frames > 0 && dt > 1e-5) {
      const double inst = 1.0 / dt;
      smoothed_fps = (smoothed_fps <= 0.0) ? inst : (0.85 * smoothed_fps + 0.15 * inst);
    }

    solver->set_R_gimbal2world(q_img);
    const auto detected_armors = armors;

    if (opts.enemy_color == "auto" && tracker->state() == "lost" && !detected_armors.empty()) {
      const auto_aim::Armor * best_rb = nullptr;
      for (const auto & a : detected_armors) {
        if (a.color != auto_aim::Color::red && a.color != auto_aim::Color::blue) continue;
        if (!best_rb ||
            std::make_tuple(a.priority, -a.confidence) <
              std::make_tuple(best_rb->priority, -best_rb->confidence)) {
          best_rb = &a;
        }
      }
      if (best_rb && best_rb->color != tracker->enemy_color()) {
        tracker->set_enemy_color(best_rb->color);
      }
    }

    auto target = tracker->track(armors, frame_ts);
    target_queue.push(TimedTarget{target, frame_ts});

    const std::string tr_state = tracker->state();
    if (!detected_armors.empty()) ++detected_frames;
    if (tr_state == "tracking") ++tracking_frames;
    ++total_frames;

    const auto [live_q, live_pose_t] = gimbal->latest_pose();
    const Eigen::Vector3d live_ypr = tools::eulers(live_q, 2, 1, 0);
    const double pose_age_ms =
      live_pose_t != std::chrono::steady_clock::time_point{}
        ? std::chrono::duration<double, std::milli>(
            std::chrono::steady_clock::now() - live_pose_t)
            .count()
        : 1e9;

    TrackingHud hud;
    hud.hud_pos = opts.hud_pos;
    hud.enemy_color_str =
      fmt::format("{} ({})", color_to_str(tracker->enemy_color()), opts.enemy_color);
    hud.dry_run = opts.dry_run;
    hud.fps = smoothed_fps;
    hud.yolo_ms = yolo_ms;
    hud.pose_age_ms = pose_age_ms;
    hud.gimbal_ypr_deg = live_ypr * kRadToDeg;
    hud.tracker_state = tr_state;
    hud.detected_count = detected_armors.size();
    hud.target = target;
    {
      std::lock_guard<std::mutex> lock(shared_mutex);
      hud.plan = shared_plan;
      hud.active_control_sent = shared_active_sent;
      hud.aim_xyza = shared_aim_xyza;
      hud.planner_ms = shared_plan_ms;
      hud.planner_hz = shared_plan_hz;
      hud.frame44 = shared_frame44;
    }
    hud.yaw_err_deg = wrap_rad_pi(hud.plan.yaw - live_ypr[0]) * kRadToDeg;
    hud.pitch_err_deg = wrap_rad_pi(hud.plan.pitch - live_ypr[1]) * kRadToDeg;

    if (!opts.headless || !opts.save_snapshot_path.empty()) {
      cv::Mat view = render_tracking_hud(frame_img, detected_armors, *solver, hud);
      if (!opts.save_snapshot_path.empty()) {
        int score = (!detected_armors.empty() ? 10 : 1) + (hud.active_control_sent ? 50 : 0) +
                    (tr_state == "tracking" ? 100 : 0);
        if (score >= best_score) {
          best_score = score;
          best_snapshot = view.clone();
        }
      }
      if (!opts.headless) {
        if (!window_created) {
          cv::namedWindow("tracking_test", cv::WINDOW_NORMAL);
          cv::resizeWindow("tracking_test", view.cols, view.rows);
          window_created = true;
        }
        cv::imshow("tracking_test", view);
        const int key = cv::waitKey(offline_video ? 10 : 1) & 0xFF;
        if (key == 'q' || key == 27) {
          user_quit = true;
          return false;
        }
      }
    }
    return true;
  };

  try {
    while (!quit && !exiter.exit()) {
      const auto now = std::chrono::steady_clock::now();
      if (opts.duration_s > 0.0 &&
          std::chrono::duration<double>(now - loop_started).count() >= opts.duration_s) {
        break;
      }

      cv::Mat img;
      std::chrono::steady_clock::time_point frame_ts;
      if (offline_video) {
        if (!video.read(img) || img.empty()) break;
        frame_ts = std::chrono::steady_clock::now();
      } else {
        camera->read(img, frame_ts);
        if (img.empty()) continue;
      }

      if (async_infer) {
        if (yolo->submit_async(img, frame_ts, static_cast<int>(submitted_frames))) {
          ++submitted_frames;
        }
        if (yolo->async_pending() < 2) continue;
        auto res = yolo->pop_async();
        if (res && !consume_frame(res->img, res->timestamp, res->armors, res->yolo_ms)) break;
      } else {
        const auto t_y0 = std::chrono::steady_clock::now();
        auto armors = yolo->detect(img, static_cast<int>(submitted_frames++));
        const double yolo_ms =
          std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t_y0).count();
        if (!consume_frame(img, frame_ts, armors, yolo_ms)) break;
      }
    }

    if (async_infer && !user_quit && !quit && !exiter.exit()) {
      while (yolo->async_pending() > 0) {
        auto res = yolo->pop_async();
        if (res && !consume_frame(res->img, res->timestamp, res->armors, res->yolo_ms)) break;
      }
    } else if (async_infer) {
      yolo->reset_async();
    }
  } catch (...) {
    quit = true;
    if (plan_thread.joinable()) plan_thread.join();
    if (!opts.dry_run) {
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
  if (!opts.dry_run) {
    // 退出前连发安全停控帧，确保云台立即释放力矩/速度参考
    gimbal->send(false, false, 0, 0, 0, 0, 0, 0);
  }
  if (window_created) cv::destroyAllWindows();

  if (!opts.save_snapshot_path.empty() && !best_snapshot.empty()) {
    const std::filesystem::path sp(opts.save_snapshot_path);
    if (sp.has_parent_path()) std::filesystem::create_directories(sp.parent_path());
    cv::imwrite(sp.string(), best_snapshot);
  }

  std::sort(abs_yaw_errs_deg.begin(), abs_yaw_errs_deg.end());
  std::sort(abs_pitch_errs_deg.begin(), abs_pitch_errs_deg.end());
  double mean_yaw_err = 0.0, mean_pitch_err = 0.0;
  for (double v : abs_yaw_errs_deg) mean_yaw_err += v;
  for (double v : abs_pitch_errs_deg) mean_pitch_err += v;
  if (!abs_yaw_errs_deg.empty()) mean_yaw_err /= static_cast<double>(abs_yaw_errs_deg.size());
  if (!abs_pitch_errs_deg.empty()) {
    mean_pitch_err /= static_cast<double>(abs_pitch_errs_deg.size());
  }

  const auto final_comm = gimbal->communication_stats();
  tools::logger()->info(
    "[tracking_test summary] frames={} detected={} tracking={} | active_track_ticks={} "
    "tx_frames={} fire_violations={} | |yaw_err| mean/p95={:.2f}/{:.2f} deg, "
    "|pitch_err| mean/p95={:.2f}/{:.2f} deg",
    total_frames, detected_frames, tracking_frames, active_track_ticks, final_comm.tx_frames,
    fire_violation_count, mean_yaw_err, percentile_sorted(abs_yaw_errs_deg, 0.95),
    mean_pitch_err, percentile_sorted(abs_pitch_errs_deg, 0.95));

  if (fire_violation_count > 0) {
    tools::logger()->error("[tracking_test] CRITICAL: fire_violation_count > 0!");
    return 1;
  }
  return total_frames > 0 ? 0 : 1;
}

int run_self_test()
{
  int master = -1, slave = -1;
  char slave_name[128]{};
  if (openpty(&master, &slave, slave_name, nullptr, nullptr) != 0) {
    throw std::runtime_error("openpty failed in tracking_test --self-test");
  }
  termios tio{};
  if (tcgetattr(slave, &tio) == 0) {
    cfmakeraw(&tio);
    tcsetattr(slave, TCSANOW, &tio);
  }

  const std::filesystem::path tmp_cfg =
    std::filesystem::temp_directory_path() / fmt::format("sp_tracking_selftest_{}.yaml", getpid());

  // 基于 configs/demo.yaml 克隆并注入虚拟串口配置
  YAML::Node cfg = YAML::LoadFile("configs/demo.yaml");
  cfg["gimbal_protocol"] = "uart44";
  cfg["com_port"] = std::string(slave_name);
  cfg["gimbal_baudrate"] = 921600;
  cfg["imu_timeout_ms"] = 300;
  cfg["imu_wait_ms"] = 50;
  cfg["imu_max_age_ms"] = 200;
  cfg["uart_mode"] = "auto_aim";
  cfg["uart_bullet_speed"] = 22.0;
  cfg["serial_imu"]["port"] = std::string(slave_name);
  cfg["serial_imu"]["baudrate"] = 921600;
  cfg["serial_imu"]["protocol"] = "uart44";
  cfg["serial_imu"]["angle_unit"] = "degrees";
  cfg["serial_imu"]["velocity_unit"] = "degrees";
  cfg["serial_imu"]["tx"]["protocol"] = "sp44";
  cfg["serial_imu"]["tx"]["angle_unit"] = "degrees";
  {
    std::ofstream out(tmp_cfg);
    out << cfg;
  }

  std::atomic<bool> stop_pty{false};
  std::atomic<uint64_t> rx_tx_frames{0};
  std::atomic<uint64_t> mode1_frames{0};
  std::atomic<uint64_t> mode2_fire_frames{0};

  // 后台模拟下位机：持续以 200 Hz 上送 44B UART 姿态帧，并解析上位机发来的每一帧 44B 命令
  std::thread mcu_sim([&]() {
    std::vector<uint8_t> tx_buf;
    auto next_up = std::chrono::steady_clock::now();
    while (!stop_pty) {
      const auto now = std::chrono::steady_clock::now();
      if (now >= next_up) {
        io::UARTGimbalToVision up{};
        up.pitch = 0.0f;
        up.roll = 0.0f;
        up.yaw = 0.0f;
        if (write(master, &up, sizeof(up)) < 0) break;
        next_up = now + 5ms;
      }
      pollfd pfd{master, POLLIN, 0};
      if (poll(&pfd, 1, 2) > 0 && (pfd.revents & POLLIN)) {
        uint8_t chunk[256];
        const ssize_t n = read(master, chunk, sizeof(chunk));
        if (n > 0) {
          tx_buf.insert(tx_buf.end(), chunk, chunk + n);
          while (tx_buf.size() >= 44) {
            if (tx_buf[0] != 'S' || tx_buf[1] != 'P') {
              tx_buf.erase(tx_buf.begin());
              continue;
            }
            if (tx_buf[43] == 0x0D) {
              ++rx_tx_frames;
              if (tx_buf[2] == 1) ++mode1_frames;
              if (tx_buf[2] == 2) ++mode2_fire_frames;
              tx_buf.erase(tx_buf.begin(), tx_buf.begin() + 44);
            } else {
              tx_buf.erase(tx_buf.begin());
            }
          }
        }
      }
    }
  });

  int rc = 1;
  try {
    Options test_opts;
    test_opts.config_path = tmp_cfg.string();
    test_opts.config_explicit = true;
    test_opts.video_path = "assets/demo/demo.avi";
    test_opts.gate_timeout_s = 0.35;
    test_opts.duration_s = 1.6;
    test_opts.headless = true;
    test_opts.enemy_color = "auto";
    rc = execute_tracking_session(test_opts);
  } catch (...) {
    stop_pty = true;
    if (mcu_sim.joinable()) mcu_sim.join();
    close(master);
    close(slave);
    std::error_code ec;
    std::filesystem::remove(tmp_cfg, ec);
    throw;
  }

  stop_pty = true;
  if (mcu_sim.joinable()) mcu_sim.join();
  close(master);
  close(slave);
  std::error_code ec;
  std::filesystem::remove(tmp_cfg, ec);

  if (rc != 0 || rx_tx_frames.load() == 0 || mode1_frames.load() == 0 ||
      mode2_fire_frames.load() != 0) {
    tools::logger()->error(
      "[tracking_test self-test] FAIL — rc={} tx_frames={} mode1_track_frames={} mode2_fire_frames={}",
      rc, rx_tx_frames.load(), mode1_frames.load(), mode2_fire_frames.load());
    return 1;
  }

  tools::logger()->info(
    "[tracking_test self-test] PASS — Gate1 + Gate2 + closed-loop tracking verified "
    "(tx_frames={}, mode1_track_frames={}, mode2_fire_frames=0)",
    rx_tx_frames.load(), mode1_frames.load());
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
  if (!opts.config_explicit && !std::filesystem::exists(opts.config_path) &&
      std::filesystem::exists("configs/standard3.yaml")) {
    opts.config_path = "configs/standard3.yaml";
  }
  return execute_tracking_session(opts);
}
catch (const std::exception & e)
{
  tools::logger()->error("[tracking_test] {}", e.what());
  return 1;
}
