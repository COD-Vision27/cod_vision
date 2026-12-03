/**
 * @file auto_calibrate_camera.cpp
 * @brief 棋盘格全流程自主相机内参 + 手眼外参标定程序（零按键自动采样 + 双重防抖/多样性门限 + 原位保留注释原子写回 YAML）。
 *
 * 支持三种工作模式（--mode=all|intrinsics|handeye，默认 all）：
 *   1. all（装车一键全标定，需连接相机与云台串口，必须显式提供方格边长 square_mm）：
 *      - 阶段 1/2（相机内参）：移动/倾斜棋盘格，经“连续 4 帧角点位移 < 1.5 px”与“7 维位姿多样性去重”
 *        自动采满目标帧数，解算 camera_matrix / distort_coeffs 并先行原子写回 YAML；
 *      - 阶段 2/2（手眼外参）：固定摆放棋盘格不动，转动云台覆盖不同 Yaw/Pitch 姿态，经“连续 4 帧角点位移 < 1.2 px
 *        且云台 IMU 帧间角变化 < 0.15 deg 双重静止门限”、“云台旋转步进 >= 3.5 deg 多样性门限”、“ΔYaw >= 8 deg 且
 *        ΔPitch >= 5 deg 双轴可观性门限”及“偶对称棋盘格 180° 刚体方向锁定”自动采样，对齐仓库标定板坐标系通过
 *        SOLVEPNP_IPPE + solvePnPRefineLM + calibrateRobotWorldHandEye (+ calibrateHandEye 交叉校验 +
 *        世界系标定板原点位置离散度 <= 0.05 m 门禁) 解算 R_camera2gimbal / t_camera2gimbal 及诊断偏角并原子写回 YAML。
 *   2. intrinsics（或传 --no-gimbal）：仅实例化 io::Camera（无需连接下位机串口），自动标定并原子写回相机内参。
 *   3. handeye：读取 YAML 中已有内参，同时打开 io::Camera 与只读 io::Gimbal，自动标定并原子写回手眼外参。
 *   4. --self-test：内置 15 视角内参 + 15 组云台多姿态（含非单位 R_gimbal2imubody 与偶对称棋盘格 180° 翻转检验）
 *      合成 1440x1080 真值渲染，跑通完整 --mode=all 闭环并严格断言内参、手眼旋转 (<0.15°)、手眼平移 (<5mm) 与 YAML 注释无损保留。
 */

#include <fmt/core.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <Eigen/Dense>  // Must precede opencv2/core/eigen.hpp
#include <algorithm>
#include <array>
#include <cctype>
#include <cfloat>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <memory>
#include <opencv2/opencv.hpp>
#include <opencv2/core/eigen.hpp>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace fs = std::filesystem;
using namespace std::chrono_literals;

namespace
{
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;

constexpr int kRequiredStableFrames = 4;
constexpr double kIntrinsicsMaxShiftPx = 1.5;
constexpr double kHandEyeMaxShiftPx = 1.2;
constexpr double kHandEyeMaxImuStepDeg = 0.15;
constexpr double kMinSampleIntervalSec = 0.45;
constexpr double kMinPoseFeatureDist = 0.11;
constexpr double kMaxHandEyeCrossCheckDeg = 3.0;

enum class CalibMode
{
  All,
  Intrinsics,
  HandEye,
};

const char * mode_to_cstr(CalibMode m)
{
  switch (m) {
    case CalibMode::All:
      return "all";
    case CalibMode::Intrinsics:
      return "intrinsics";
    case CalibMode::HandEye:
      return "handeye";
  }
  return "all";
}

struct Options
{
  std::string config_path;
  CalibMode mode = CalibMode::All;
  bool mode_explicit = false;
  bool no_gimbal = false;

  int cols = 0;
  int rows = 0;
  double square_mm = 20.0;
  bool square_mm_set = false;

  // Stage 1 (Intrinsics) parameters
  int samples = 18;
  int min_samples = 8;
  double max_error_px = 2.0;

  // Stage 2 (Hand-Eye) parameters
  int handeye_samples = 15;
  int min_handeye_samples = 8;
  double min_gimbal_step_deg = 3.5;
  double min_yaw_span_deg = 8.0;
  double min_pitch_span_deg = 5.0;
  double max_board_pos_rms_m = 0.05;
  double prep_sec = 2.0;

  bool headless = false;
  std::string images_dir;
  std::string handeye_images_dir;
  std::string save_images_dir;
  bool self_test = false;
  bool help = false;
};

void print_usage(const char * prog)
{
  std::cout
    << "Usage:\n"
    << "  " << prog << " <config-path> <cols>x<rows> <square_mm> [options]        # 默认 --mode=all (内参 + 手眼全标定)\n"
    << "  " << prog << " <config-path> <cols>x<rows> --no-gimbal [options]        # 仅标定相机内参 (无需串口)\n"
    << "  " << prog << " <config-path> <cols>x<rows> <square_mm> --mode=handeye   # 仅标定手眼外参 (复用已有内参)\n"
    << "  " << prog << " --self-test\n\n"
    << "Autonomous chessboard camera intrinsic + robot-world/hand-eye calibrator.\n"
    << "Note: <cols>x<rows> specifies INNER corners (e.g. a 12x9 square board has 11x8 inner corners).\n"
    << "      In --mode=all (default) or --mode=handeye, <square_mm> MUST be explicitly provided.\n\n"
    << "Options:\n"
    << "  -h, --help                       Show this help message and exit\n"
    << "  --mode=<all|intrinsics|handeye>  Calibration workflow mode (default: all)\n"
    << "  --no-gimbal                      Switch to intrinsics-only mode without opening gimbal serial\n"
    << "  --config=<path>                  Target YAML config file to read & update atomically in-place\n"
    << "  --cols=<int>                     Chessboard inner corner columns (>= 3)\n"
    << "  --rows=<int>                     Chessboard inner corner rows (>= 3)\n"
    << "  --square-mm=<float>              Chessboard square side length in mm (required for all/handeye;\n"
    << "                                   optional default 20.0 for intrinsics-only)\n"
    << "  --samples=<int>                  Stage 1 intrinsics target frames (default: 18)\n"
    << "  --min-samples=<int>              Stage 1 minimum frames to solve (default: 8)\n"
    << "  --max-error-px=<float>           Maximum allowed mean reprojection error in px (default: 2.0)\n"
    << "  --handeye-samples=<int>          Stage 2 hand-eye target frames (default: 15)\n"
    << "  --min-handeye-samples=<int>      Stage 2 minimum frames to solve (default: 8)\n"
    << "  --min-gimbal-step-deg=<float>    Minimum gimbal rotation angle between hand-eye samples (default: 3.5)\n"
    << "  --min-yaw-span-deg=<float>       Minimum required gimbal Yaw span in deg (default: 8.0)\n"
    << "  --min-pitch-span-deg=<float>     Minimum required gimbal Pitch span in deg (default: 5.0)\n"
    << "  --max-board-pos-rms-m=<float>    Maximum world-frame board origin scatter RMS in m (default: 0.05)\n"
    << "  --prep-sec=<float>               Preparation countdown before Stage 2 in live mode (default: 2.0)\n"
    << "  --headless                       Disable GUI preview window (auto-enabled if DISPLAY is unset)\n"
    << "  --images-dir=<dir>               Offline calibration directory (handeye reads paired <stem>.txt wxyz)\n"
    << "  --handeye-images-dir=<dir>       Optional separate offline directory for Stage 2 in --mode=all\n"
    << "  --save-images=<dir>              Save accepted raw images (and <idx>.txt quaternions) to <dir>\n"
    << "  --self-test                      Run synthetic 1440x1080 Stage 1 + Stage 2 closed-loop self-test\n";
}

bool parse_int_strict(const std::string & s, int & out)
{
  try {
    size_t idx = 0;
    const long v = std::stol(s, &idx, 10);
    if (idx != s.size() || v < std::numeric_limits<int>::min() ||
        v > std::numeric_limits<int>::max()) {
      return false;
    }
    out = static_cast<int>(v);
    return true;
  } catch (...) {
    return false;
  }
}

bool parse_double_strict(const std::string & s, double & out)
{
  try {
    size_t idx = 0;
    out = std::stod(s, &idx);
    return idx == s.size() && std::isfinite(out);
  } catch (...) {
    return false;
  }
}

bool parse_dims_token(const std::string & token, int & cols, int & rows)
{
  const auto pos = token.find_first_of("xX*");
  if (pos == std::string::npos || pos == 0 || pos + 1 >= token.size()) return false;
  int c = 0, r = 0;
  if (!parse_int_strict(token.substr(0, pos), c) || !parse_int_strict(token.substr(pos + 1), r)) {
    return false;
  }
  cols = c;
  rows = r;
  return true;
}

bool parse_mode_token(const std::string & s, CalibMode & mode)
{
  if (s == "all") {
    mode = CalibMode::All;
    return true;
  }
  if (s == "intrinsics" || s == "intrinsic" || s == "camera") {
    mode = CalibMode::Intrinsics;
    return true;
  }
  if (s == "handeye" || s == "hand-eye" || s == "extrinsics") {
    mode = CalibMode::HandEye;
    return true;
  }
  return false;
}

bool has_gui_environment()
{
  const char * disp = std::getenv("DISPLAY");
  const char * wayland = std::getenv("WAYLAND_DISPLAY");
  return (disp && disp[0] != '\0') || (wayland && wayland[0] != '\0');
}

bool parse_cli(int argc, char * argv[], Options & opts)
{
  std::vector<std::string> positional;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    if (arg == "-h" || arg == "--help" || arg == "-?" || arg == "--usage") {
      opts.help = true;
      return true;
    }
    if (arg == "--self-test") {
      opts.self_test = true;
      continue;
    }
    if (arg == "--headless") {
      opts.headless = true;
      continue;
    }
    if (arg == "--no-gimbal") {
      opts.no_gimbal = true;
      continue;
    }

    auto consume = [&](const std::string & prefix, std::string & val) -> bool {
      if (arg.rfind(prefix + "=", 0) == 0) {
        val = arg.substr(prefix.size() + 1);
        return true;
      }
      if (arg == prefix) {
        if (i + 1 >= argc) throw std::invalid_argument("Missing value after " + prefix);
        val = argv[++i];
        return true;
      }
      return false;
    };

    std::string val;
    try {
      if (consume("--mode", val)) {
        if (!parse_mode_token(val, opts.mode)) {
          tools::logger()->error(
            "[auto_calibrate] Invalid --mode='{}' (expected all|intrinsics|handeye)", val);
          return false;
        }
        opts.mode_explicit = true;
        continue;
      }
      if (consume("--config", val) || consume("-c", val)) {
        opts.config_path = val;
        continue;
      }
      if (consume("--pattern", val)) {
        if (!parse_dims_token(val, opts.cols, opts.rows)) {
          tools::logger()->error("[auto_calibrate] Invalid --pattern='{}' (expected COLSxROWS)", val);
          return false;
        }
        continue;
      }
      if (consume("--cols", val)) {
        if (!parse_int_strict(val, opts.cols)) {
          tools::logger()->error("[auto_calibrate] Invalid --cols='{}'", val);
          return false;
        }
        continue;
      }
      if (consume("--rows", val)) {
        if (!parse_int_strict(val, opts.rows)) {
          tools::logger()->error("[auto_calibrate] Invalid --rows='{}'", val);
          return false;
        }
        continue;
      }
      if (consume("--square-mm", val)) {
        if (!parse_double_strict(val, opts.square_mm) || opts.square_mm <= 0.0) {
          tools::logger()->error("[auto_calibrate] --square-mm must be > 0");
          return false;
        }
        opts.square_mm_set = true;
        continue;
      }
      if (consume("--samples", val)) {
        if (!parse_int_strict(val, opts.samples) || opts.samples < 4) {
          tools::logger()->error("[auto_calibrate] --samples must be >= 4");
          return false;
        }
        continue;
      }
      if (consume("--min-samples", val)) {
        if (!parse_int_strict(val, opts.min_samples) || opts.min_samples < 4) {
          tools::logger()->error("[auto_calibrate] --min-samples must be >= 4");
          return false;
        }
        continue;
      }
      if (consume("--max-error-px", val)) {
        if (!parse_double_strict(val, opts.max_error_px) || opts.max_error_px <= 0.0) {
          tools::logger()->error("[auto_calibrate] --max-error-px must be > 0");
          return false;
        }
        continue;
      }
      if (consume("--handeye-samples", val)) {
        if (!parse_int_strict(val, opts.handeye_samples) || opts.handeye_samples < 4) {
          tools::logger()->error("[auto_calibrate] --handeye-samples must be >= 4");
          return false;
        }
        continue;
      }
      if (consume("--min-handeye-samples", val)) {
        if (!parse_int_strict(val, opts.min_handeye_samples) || opts.min_handeye_samples < 4) {
          tools::logger()->error("[auto_calibrate] --min-handeye-samples must be >= 4");
          return false;
        }
        continue;
      }
      if (consume("--min-gimbal-step-deg", val)) {
        if (!parse_double_strict(val, opts.min_gimbal_step_deg) || opts.min_gimbal_step_deg <= 0.0) {
          tools::logger()->error("[auto_calibrate] --min-gimbal-step-deg must be > 0");
          return false;
        }
        continue;
      }
      if (consume("--min-yaw-span-deg", val)) {
        if (!parse_double_strict(val, opts.min_yaw_span_deg) || opts.min_yaw_span_deg < 0.0) {
          tools::logger()->error("[auto_calibrate] --min-yaw-span-deg must be >= 0");
          return false;
        }
        continue;
      }
      if (consume("--min-pitch-span-deg", val)) {
        if (!parse_double_strict(val, opts.min_pitch_span_deg) || opts.min_pitch_span_deg < 0.0) {
          tools::logger()->error("[auto_calibrate] --min-pitch-span-deg must be >= 0");
          return false;
        }
        continue;
      }
      if (consume("--max-board-pos-rms-m", val)) {
        if (!parse_double_strict(val, opts.max_board_pos_rms_m) || opts.max_board_pos_rms_m <= 0.0) {
          tools::logger()->error("[auto_calibrate] --max-board-pos-rms-m must be > 0");
          return false;
        }
        continue;
      }
      if (consume("--prep-sec", val)) {
        if (!parse_double_strict(val, opts.prep_sec) || opts.prep_sec < 0.0) {
          tools::logger()->error("[auto_calibrate] --prep-sec must be >= 0");
          return false;
        }
        continue;
      }
      if (consume("--images-dir", val)) {
        opts.images_dir = val;
        continue;
      }
      if (consume("--handeye-images-dir", val)) {
        opts.handeye_images_dir = val;
        continue;
      }
      if (consume("--save-images", val)) {
        opts.save_images_dir = val;
        continue;
      }
    } catch (const std::exception & e) {
      tools::logger()->error("[auto_calibrate] {}", e.what());
      return false;
    }

    if (!arg.empty() && arg[0] == '-') {
      tools::logger()->error("[auto_calibrate] Unknown option: {}", arg);
      return false;
    }
    positional.push_back(arg);
  }

  if (opts.self_test) return true;

  if (opts.no_gimbal) {
    if (opts.mode_explicit && opts.mode == CalibMode::HandEye) {
      tools::logger()->error(
        "[auto_calibrate] 参数冲突：--mode=handeye 需要云台四元数姿态，不能与 --no-gimbal 同时使用！");
      return false;
    }
    opts.mode = CalibMode::Intrinsics;
  }

  for (const auto & pos : positional) {
    int c = 0, r = 0;
    double sq = 0.0;
    if (opts.cols == 0 && opts.rows == 0 && parse_dims_token(pos, c, r) && !fs::exists(pos)) {
      opts.cols = c;
      opts.rows = r;
    } else if (parse_double_strict(pos, sq) && !fs::exists(pos)) {
      if (sq <= 0.0) {
        tools::logger()->error("[auto_calibrate] 方格边长 square_mm 必须为正数（收到 '{}'）", pos);
        return false;
      }
      if (opts.square_mm_set && std::abs(opts.square_mm - sq) > 1e-6) {
        tools::logger()->error(
          "[auto_calibrate] 位置参数方格边长 ({}) 与 --square-mm ({}) 不一致！", sq, opts.square_mm);
        return false;
      }
      opts.square_mm = sq;
      opts.square_mm_set = true;
    } else if (opts.config_path.empty()) {
      opts.config_path = pos;
    } else if (opts.cols == 0 && opts.rows == 0 && parse_dims_token(pos, c, r)) {
      opts.cols = c;
      opts.rows = r;
    } else {
      tools::logger()->error("[auto_calibrate] Unexpected positional argument: '{}'", pos);
      return false;
    }
  }

  if (opts.config_path.empty() || opts.cols < 3 || opts.rows < 3) {
    tools::logger()->error(
      "[auto_calibrate] 缺少必选参数：请提供 <配置文件路径> 与棋盘格内角点 <列>x<行>（均 >= 3）。");
    return false;
  }

  if ((opts.mode == CalibMode::All || opts.mode == CalibMode::HandEye) && !opts.square_mm_set) {
    tools::logger()->error(
      "[auto_calibrate] 错误：在 --mode={} 模式下，手眼外参平移向量 t_camera2gimbal（单位：米）直接依赖物理尺度，"
      "必须显式提供棋盘格方格间距（mm）！\n"
      "  示例 1（装车一键全标定）：./scripts/auto_calibrate.sh {} {}x{} 25\n"
      "  示例 2（仅标定相机内参）：./scripts/auto_calibrate.sh {} {}x{} --no-gimbal",
      mode_to_cstr(opts.mode), opts.config_path, opts.cols, opts.rows, opts.config_path, opts.cols,
      opts.rows);
    return false;
  }

  if (opts.samples < opts.min_samples) {
    opts.samples = opts.min_samples;
  }
  if (opts.handeye_samples < opts.min_handeye_samples) {
    opts.handeye_samples = opts.min_handeye_samples;
  }
  if (!has_gui_environment()) {
    opts.headless = true;
  }
  return true;
}

// ============================================================================
// Chessboard Corner Detection, Orientation Canonicalization & Math Helpers
// ============================================================================

std::vector<cv::Point3f> build_chessboard_object_points(
  const cv::Size & pattern_size, double square_mm)
{
  std::vector<cv::Point3f> pts;
  pts.reserve(static_cast<size_t>(pattern_size.width * pattern_size.height));
  const float s = static_cast<float>(square_mm);
  for (int r = 0; r < pattern_size.height; ++r) {
    for (int c = 0; c < pattern_size.width; ++c) {
      pts.emplace_back(c * s, r * s, 0.0f);
    }
  }
  return pts;
}

// Centered Z=0 plane coordinates P_std(i, j) = [(j - 0.5*(cols-1))*s, (i - 0.5*(rows-1))*s, 0]
// used for SOLVEPNP_IPPE + solvePnPRefineLM before exact SO(3) conversion to P_board.
std::vector<cv::Point3f> build_centered_std_points(
  const cv::Size & pattern_size, double square_mm)
{
  std::vector<cv::Point3f> pts;
  pts.reserve(static_cast<size_t>(pattern_size.width * pattern_size.height));
  const double cx = 0.5 * (pattern_size.width - 1);
  const double cy = 0.5 * (pattern_size.height - 1);
  for (int i = 0; i < pattern_size.height; ++i) {
    for (int j = 0; j < pattern_size.width; ++j) {
      pts.emplace_back(
        static_cast<float>((j - cx) * square_mm),
        static_cast<float>((i - cy) * square_mm),
        0.0f);
    }
  }
  return pts;
}

// Stage 1 (intrinsics) 180-degree planar canonicalization.
void canonicalize_corner_order(std::vector<cv::Point2f> & corners)
{
  if (corners.size() < 2) return;
  const cv::Point2f d = corners.back() - corners.front();
  if (d.x + 0.25f * d.y < 0.0f) {
    std::reverse(corners.begin(), corners.end());
  }
}

// Stage 2 (hand-eye) rigid 180-degree orientation lock (det = +1 in-plane rotation, never mirror!).
// When |gimbal_roll_deg| < 75 deg, enforces first-row vector (corners[cols-1] - corners[0]).x > 0
// so even-symmetric boards (cols & rows same parity) never suffer Rz(180 deg) jumps across frames.
void canonicalize_handeye_corners(
  std::vector<cv::Point2f> & corners, const cv::Size & pattern_size, double gimbal_roll_deg)
{
  const int cols = pattern_size.width;
  const int rows = pattern_size.height;
  if (static_cast<int>(corners.size()) != cols * rows || cols < 2 || rows < 2) return;

  if (std::abs(gimbal_roll_deg) < 75.0) {
    // If square pattern (cols == rows), OpenCV can also rotate by +-90 deg in-plane (all det=+1).
    if (cols == rows) {
      auto rotate_90_cw = [&](const std::vector<cv::Point2f> & src) {
        std::vector<cv::Point2f> dst(src.size());
        for (int i = 0; i < rows; ++i) {
          for (int j = 0; j < cols; ++j) {
            dst[static_cast<size_t>(j * cols + (rows - 1 - i))] =
              src[static_cast<size_t>(i * cols + j)];
          }
        }
        return dst;
      };
      std::vector<cv::Point2f> best = corners;
      double best_dx = -1e18;
      std::vector<cv::Point2f> cur = corners;
      for (int rot = 0; rot < 4; ++rot) {
        const cv::Point2f vx = cur[static_cast<size_t>(cols - 1)] - cur[0];
        const cv::Point2f vy = cur[static_cast<size_t>((rows - 1) * cols)] - cur[0];
        const double cross = static_cast<double>(vx.x) * vy.y - static_cast<double>(vx.y) * vy.x;
        if (cross > 0.0 && vx.x > best_dx) {
          best_dx = vx.x;
          best = cur;
        }
        cur = rotate_90_cw(cur);
      }
      corners = std::move(best);
      return;
    }

    const float dx = corners[static_cast<size_t>(cols - 1)].x - corners[0].x;
    if (dx < 0.0f) {
      std::reverse(corners.begin(), corners.end());
    }
  }
}

bool detect_chessboard_raw(
  const cv::Mat & img, const cv::Size & pattern_size, std::vector<cv::Point2f> & corners)
{
  if (img.empty()) return false;
  cv::Mat gray;
  if (img.channels() == 3) {
    cv::cvtColor(img, gray, cv::COLOR_BGR2GRAY);
  } else if (img.channels() == 4) {
    cv::cvtColor(img, gray, cv::COLOR_BGRA2GRAY);
  } else {
    gray = img;
  }

  corners.clear();
  bool found = false;
  try {
    found = cv::findChessboardCornersSB(
      gray, pattern_size, corners, cv::CALIB_CB_NORMALIZE_IMAGE);
  } catch (const cv::Exception &) {
    found = false;
  }

  if (!found) {
    const int flags = cv::CALIB_CB_ADAPTIVE_THRESH | cv::CALIB_CB_NORMALIZE_IMAGE |
                      cv::CALIB_CB_FAST_CHECK;
    found = cv::findChessboardCorners(gray, pattern_size, corners, flags);
    if (found) {
      const cv::TermCriteria subpix_crit(
        cv::TermCriteria::EPS + cv::TermCriteria::COUNT, 40, 0.001);
      cv::cornerSubPix(gray, corners, cv::Size(11, 11), cv::Size(-1, -1), subpix_crit);
    }
  }

  return found && static_cast<int>(corners.size()) == pattern_size.width * pattern_size.height;
}

bool detect_chessboard(
  const cv::Mat & img, const cv::Size & pattern_size, std::vector<cv::Point2f> & corners)
{
  if (!detect_chessboard_raw(img, pattern_size, corners)) return false;
  canonicalize_corner_order(corners);
  return true;
}

double mean_corner_displacement_px(
  const std::vector<cv::Point2f> & a, const std::vector<cv::Point2f> & b, bool allow_reverse = true)
{
  if (a.size() != b.size() || a.empty()) return std::numeric_limits<double>::infinity();
  double sum_fwd = 0.0;
  double sum_rev = 0.0;
  const size_t n = a.size();
  for (size_t i = 0; i < n; ++i) {
    sum_fwd += cv::norm(a[i] - b[i]);
    sum_rev += cv::norm(a[i] - b[n - 1 - i]);
  }
  const double best = allow_reverse ? std::min(sum_fwd, sum_rev) : sum_fwd;
  return best / static_cast<double>(n);
}

double rotation_angle_deg(const Eigen::Matrix3d & R_a, const Eigen::Matrix3d & R_b)
{
  const Eigen::Matrix3d dR = R_a.transpose() * R_b;
  const Eigen::Vector3d v(
    dR(2, 1) - dR(1, 2), dR(0, 2) - dR(2, 0), dR(1, 0) - dR(0, 1));
  const double sin_norm = 0.5 * v.norm();
  const double cos_val = 0.5 * (dR.trace() - 1.0);
  return std::atan2(sin_norm, cos_val) * kRadToDeg;
}

double quat_angle_deg(const Eigen::Quaterniond & qa, const Eigen::Quaterniond & qb)
{
  const Eigen::Quaterniond a = qa.normalized();
  const Eigen::Quaterniond b = qb.normalized();
  Eigen::Vector4d ca = a.coeffs();
  Eigen::Vector4d cb = b.coeffs();
  if (ca.dot(cb) < 0.0) cb = -cb;
  return 2.0 * std::atan2((ca - cb).norm(), (ca + cb).norm()) * kRadToDeg;
}

// Minimal covering arc span on S^1 (degrees), immune to +-180 deg wrap-around!
double circular_angle_span_deg(const std::vector<double> & angles_deg)
{
  if (angles_deg.size() < 2) return 0.0;
  std::vector<double> norm_deg;
  norm_deg.reserve(angles_deg.size());
  for (double a : angles_deg) {
    double x = std::fmod(a + 180.0, 360.0);
    if (x < 0.0) x += 360.0;
    norm_deg.push_back(x - 180.0);
  }
  std::sort(norm_deg.begin(), norm_deg.end());
  double max_gap = (norm_deg.front() + 360.0) - norm_deg.back();
  for (size_t i = 0; i + 1 < norm_deg.size(); ++i) {
    max_gap = std::max(max_gap, norm_deg[i + 1] - norm_deg[i]);
  }
  return std::max(0.0, 360.0 - max_gap);
}

using PoseFeature = std::array<double, 7>;

PoseFeature compute_pose_feature(
  const std::vector<cv::Point2f> & corners, const cv::Size & pattern_size, const cv::Size & img_size)
{
  cv::Point2d mean_pt(0.0, 0.0);
  for (const auto & p : corners) {
    mean_pt.x += p.x;
    mean_pt.y += p.y;
  }
  mean_pt.x /= static_cast<double>(corners.size());
  mean_pt.y /= static_cast<double>(corners.size());

  const int cols = pattern_size.width;
  const int rows = pattern_size.height;
  const cv::Point2f & tl = corners[0];
  const cv::Point2f & tr = corners[static_cast<size_t>(cols - 1)];
  const cv::Point2f & bl = corners[static_cast<size_t>((rows - 1) * cols)];
  const cv::Point2f & br = corners[static_cast<size_t>(rows * cols - 1)];

  const double w = std::max(1, img_size.width);
  const double h = std::max(1, img_size.height);
  const double diag = std::hypot(w, h);

  const double top_len = cv::norm(tr - tl);
  const double bot_len = cv::norm(br - bl);
  const double left_len = cv::norm(bl - tl);
  const double right_len = cv::norm(br - tr);
  const double span = 0.5 * (cv::norm(br - tl) + cv::norm(bl - tr));

  const double persp_tb = 1.6 * (top_len - bot_len) / (top_len + bot_len + 1e-6);
  const double persp_lr = 1.6 * (left_len - right_len) / (left_len + right_len + 1e-6);
  const double theta =
    std::atan2(static_cast<double>(tr.y - tl.y), static_cast<double>(tr.x - tl.x));

  return {
    mean_pt.x / w,
    mean_pt.y / h,
    span / diag,
    persp_tb,
    persp_lr,
    0.15 * std::cos(2.0 * theta),
    0.15 * std::sin(2.0 * theta),
  };
}

double pose_feature_distance(const PoseFeature & a, const PoseFeature & b)
{
  double sq = 0.0;
  for (size_t i = 0; i < a.size(); ++i) {
    const double d = a[i] - b[i];
    sq += d * d;
  }
  return std::sqrt(sq);
}

double min_distance_to_existing(
  const PoseFeature & cand, const std::vector<PoseFeature> & accepted)
{
  if (accepted.empty()) return std::numeric_limits<double>::infinity();
  double min_d = std::numeric_limits<double>::infinity();
  for (const auto & prev : accepted) {
    min_d = std::min(min_d, pose_feature_distance(cand, prev));
  }
  return min_d;
}

double min_gimbal_angle_to_existing(
  const Eigen::Matrix3d & R_gimbal2world, const std::vector<Eigen::Matrix3d> & accepted_R)
{
  if (accepted_R.empty()) return std::numeric_limits<double>::infinity();
  double min_deg = std::numeric_limits<double>::infinity();
  for (const auto & prev : accepted_R) {
    min_deg = std::min(min_deg, rotation_angle_deg(prev, R_gimbal2world));
  }
  return min_deg;
}

class StabilityTracker
{
public:
  struct Status
  {
    int streak = 0;
    double shift_px = 0.0;
    bool stable = false;
  };

  Status update(bool detected, const std::vector<cv::Point2f> & corners)
  {
    if (!detected) {
      streak_ = 0;
      prev_corners_.clear();
      return {0, std::numeric_limits<double>::infinity(), false};
    }
    if (prev_corners_.empty()) {
      prev_corners_ = corners;
      streak_ = 1;
      return {1, 0.0, false};
    }
    const double shift = mean_corner_displacement_px(prev_corners_, corners, true);
    prev_corners_ = corners;
    if (shift < kIntrinsicsMaxShiftPx) {
      ++streak_;
    } else {
      streak_ = 1;
    }
    return {streak_, shift, streak_ >= kRequiredStableFrames};
  }

  void reset_after_capture()
  {
    streak_ = 0;
    prev_corners_.clear();
  }

private:
  int streak_ = 0;
  std::vector<cv::Point2f> prev_corners_;
};

// Camera (< 1.2 px) + IMU (< 0.15 deg) dual stillness gate for Stage 2 Hand-Eye calibration.
class HandEyeStabilityTracker
{
public:
  struct Status
  {
    int streak = 0;
    double shift_px = 0.0;
    double imu_step_deg = 0.0;
    bool stable = false;
  };

  Status update(
    bool detected, const std::vector<cv::Point2f> & corners, const Eigen::Quaterniond & q)
  {
    if (!detected) {
      streak_ = 0;
      prev_corners_.clear();
      has_prev_q_ = false;
      return {
        0, std::numeric_limits<double>::infinity(), std::numeric_limits<double>::infinity(), false};
    }
    if (prev_corners_.empty() || !has_prev_q_) {
      prev_corners_ = corners;
      prev_q_ = q.normalized();
      has_prev_q_ = true;
      streak_ = 1;
      return {1, 0.0, 0.0, false};
    }
    const double shift = mean_corner_displacement_px(prev_corners_, corners, false);
    const double imu_step = quat_angle_deg(prev_q_, q);
    prev_corners_ = corners;
    prev_q_ = q.normalized();
    if (shift < kHandEyeMaxShiftPx && imu_step < kHandEyeMaxImuStepDeg) {
      ++streak_;
    } else {
      streak_ = 1;
    }
    return {streak_, shift, imu_step, streak_ >= kRequiredStableFrames};
  }

  void reset_after_capture()
  {
    streak_ = 0;
    prev_corners_.clear();
    has_prev_q_ = false;
  }

private:
  int streak_ = 0;
  std::vector<cv::Point2f> prev_corners_;
  Eigen::Quaterniond prev_q_ = Eigen::Quaterniond::Identity();
  bool has_prev_q_ = false;
};

// ============================================================================
// Solvers: Stage 1 (Intrinsics) & Stage 2 (Robot-World / Hand-Eye Extrinsics)
// ============================================================================

struct IntrinsicsResult
{
  std::array<double, 9> camera_matrix{};
  std::array<double, 5> distort_coeffs{};
  double reprojection_error_px = 0.0;
};

struct HandEyeSample
{
  std::vector<cv::Point2f> corners;
  Eigen::Quaterniond q = Eigen::Quaterniond::Identity();
  Eigen::Matrix3d R_gimbal2world = Eigen::Matrix3d::Identity();
  Eigen::Vector3d gimbal_ypr_deg = Eigen::Vector3d::Zero();
};

struct HandEyeResult
{
  std::array<double, 9> R_camera2gimbal{};
  std::array<double, 3> t_camera2gimbal{};  // meters
  Eigen::Vector3d camera_ypr_deg = Eigen::Vector3d::Zero();
  Eigen::Vector3d board_ypr_deg = Eigen::Vector3d::Zero();
  double board_distance_m = 0.0;
  double board_pos_rms_m = 0.0;
  double rot_cross_check_deg = 0.0;
  double mean_pnp_reproj_px = 0.0;
  double yaw_span_deg = 0.0;
  double pitch_span_deg = 0.0;
};

IntrinsicsResult solve_intrinsics(
  const std::vector<std::vector<cv::Point2f>> & img_points, const cv::Size & pattern_size,
  double square_mm, const cv::Size & img_size, double max_error_px)
{
  if (img_points.empty()) {
    throw std::runtime_error("No chessboard samples available for intrinsic calibration");
  }
  const auto proto_obj = build_chessboard_object_points(pattern_size, square_mm);
  std::vector<std::vector<cv::Point3f>> obj_points(img_points.size(), proto_obj);

  cv::Mat K, D;
  std::vector<cv::Mat> rvecs, tvecs;
  const cv::TermCriteria criteria(
    cv::TermCriteria::COUNT + cv::TermCriteria::EPS, 100, DBL_EPSILON);
  cv::calibrateCamera(
    obj_points, img_points, img_size, K, D, rvecs, tvecs, cv::CALIB_FIX_K3, criteria);

  if (K.rows != 3 || K.cols != 3) {
    throw std::runtime_error("calibrateCamera returned unexpected camera_matrix shape");
  }
  cv::Mat K64, D64;
  K.convertTo(K64, CV_64F);
  D.convertTo(D64, CV_64F);

  double error_sum = 0.0;
  size_t total_points = 0;
  for (size_t i = 0; i < obj_points.size(); ++i) {
    std::vector<cv::Point2f> reproj;
    cv::projectPoints(obj_points[i], rvecs[i], tvecs[i], K64, D64, reproj);
    total_points += reproj.size();
    for (size_t j = 0; j < reproj.size(); ++j) {
      error_sum += cv::norm(img_points[i][j] - reproj[j]);
    }
  }
  const double mean_err =
    total_points > 0 ? (error_sum / static_cast<double>(total_points)) : 1e9;

  IntrinsicsResult res;
  res.reprojection_error_px = mean_err;
  for (int i = 0; i < 9; ++i) {
    res.camera_matrix[static_cast<size_t>(i)] = K64.at<double>(i / 3, i % 3);
    if (!std::isfinite(res.camera_matrix[static_cast<size_t>(i)])) {
      throw std::runtime_error("Calibrated camera_matrix contains non-finite value");
    }
  }
  const size_t d_len = D64.total();
  for (size_t i = 0; i < 5; ++i) {
    res.distort_coeffs[i] = (i < d_len) ? D64.at<double>(static_cast<int>(i)) : 0.0;
    if (!std::isfinite(res.distort_coeffs[i])) {
      throw std::runtime_error("Calibrated distort_coeffs contains non-finite value");
    }
  }

  if (res.camera_matrix[0] <= 10.0 || res.camera_matrix[4] <= 10.0) {
    throw std::runtime_error("Calibrated focal lengths fx/fy are non-positive or degenerate");
  }
  if (!std::isfinite(mean_err) || mean_err > max_error_px) {
    throw std::runtime_error(fmt::format(
      "Mean reprojection error {:.4f}px exceeds threshold {:.4f}px (config NOT modified)",
      mean_err, max_error_px));
  }
  return res;
}

Eigen::Matrix3d load_R_gimbal2imubody(const fs::path & config_path)
{
  const YAML::Node yaml = YAML::LoadFile(config_path.string());
  if (!yaml["R_gimbal2imubody"]) {
    return Eigen::Matrix3d::Identity();
  }
  const auto data = yaml["R_gimbal2imubody"].as<std::vector<double>>();
  if (data.size() != 9) {
    throw std::runtime_error("YAML R_gimbal2imubody must have 9 elements");
  }
  for (double v : data) {
    if (!std::isfinite(v)) throw std::runtime_error("YAML R_gimbal2imubody has non-finite value");
  }
  return Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(data.data());
}

IntrinsicsResult load_existing_intrinsics(const fs::path & config_path)
{
  const YAML::Node yaml = YAML::LoadFile(config_path.string());
  if (!yaml["camera_matrix"] || !yaml["distort_coeffs"]) {
    throw std::runtime_error(
      "YAML missing camera_matrix or distort_coeffs required for --mode=handeye");
  }
  const auto cm = yaml["camera_matrix"].as<std::vector<double>>();
  const auto dc = yaml["distort_coeffs"].as<std::vector<double>>();
  if (cm.size() != 9 || dc.size() < 4) {
    throw std::runtime_error("Invalid camera_matrix (need 9) or distort_coeffs (need >=4) in YAML");
  }
  IntrinsicsResult res;
  for (size_t i = 0; i < 9; ++i) {
    if (!std::isfinite(cm[i])) throw std::runtime_error("Non-finite camera_matrix in YAML");
    res.camera_matrix[i] = cm[i];
  }
  for (size_t i = 0; i < 5; ++i) {
    const double v = (i < dc.size()) ? dc[i] : 0.0;
    if (!std::isfinite(v)) throw std::runtime_error("Non-finite distort_coeffs in YAML");
    res.distort_coeffs[i] = v;
  }
  if (res.camera_matrix[0] <= 10.0 || res.camera_matrix[4] <= 10.0) {
    throw std::runtime_error("Existing YAML focal lengths fx/fy are invalid");
  }
  return res;
}

Eigen::Matrix3d compute_R_gimbal2world(
  const Eigen::Matrix3d & R_gimbal2imubody, const Eigen::Quaterniond & q)
{
  const Eigen::Matrix3d R_imubody2imuabs = q.normalized().toRotationMatrix();
  return R_gimbal2imubody.transpose() * R_imubody2imuabs * R_gimbal2imubody;
}

// Solves planar chessboard PnP via SOLVEPNP_IPPE + solvePnPRefineLM on Z=0 centered plane P_std,
// then applies exact det=+1 orthogonal change-of-basis R_std<-board = [[0,-1,0],[0,0,-1],[1,0,0]]
// so (rvec_board, tvec_board) 100% match P_board(i,j) = [0, (-j+0.5*(c-1))*s, (-i+0.5*(r-1))*s].
bool solve_board_pnp_repo_frame(
  const std::vector<cv::Point3f> & pts_std, const std::vector<cv::Point2f> & corners,
  const cv::Mat & K_cv, const cv::Mat & D_cv, cv::Mat & rvec_board, cv::Mat & tvec_board,
  double & reproj_err_px)
{
  cv::Mat rvec_std, tvec_std;
  bool ok = false;
  try {
    ok = cv::solvePnP(
      pts_std, corners, K_cv, D_cv, rvec_std, tvec_std, false, cv::SOLVEPNP_IPPE);
  } catch (const cv::Exception &) {
    ok = false;
  }
  if (!ok) {
    ok = cv::solvePnP(
      pts_std, corners, K_cv, D_cv, rvec_std, tvec_std, false, cv::SOLVEPNP_ITERATIVE);
  }
  if (!ok) return false;

  rvec_std.convertTo(rvec_std, CV_64F);
  tvec_std.convertTo(tvec_std, CV_64F);
  cv::solvePnPRefineLM(pts_std, corners, K_cv, D_cv, rvec_std, tvec_std);

  if (!std::isfinite(tvec_std.at<double>(0)) || !std::isfinite(tvec_std.at<double>(1)) ||
      !std::isfinite(tvec_std.at<double>(2)) || tvec_std.at<double>(2) <= 20.0) {
    return false;
  }

  std::vector<cv::Point2f> proj;
  cv::projectPoints(pts_std, rvec_std, tvec_std, K_cv, D_cv, proj);
  double sum_err = 0.0;
  for (size_t k = 0; k < corners.size(); ++k) {
    sum_err += cv::norm(corners[k] - proj[k]);
  }
  reproj_err_px = sum_err / static_cast<double>(corners.size());

  cv::Mat R_cam_from_std;
  cv::Rodrigues(rvec_std, R_cam_from_std);
  const cv::Mat R_std_from_board = (cv::Mat_<double>(3, 3) <<
     0.0, -1.0,  0.0,
     0.0,  0.0, -1.0,
     1.0,  0.0,  0.0);
  const cv::Mat R_cam_from_board = R_cam_from_std * R_std_from_board;
  cv::Rodrigues(R_cam_from_board, rvec_board);
  tvec_board = tvec_std.clone();
  return true;
}

HandEyeResult solve_handeye_extrinsics(
  const std::vector<HandEyeSample> & samples, const cv::Size & pattern_size, double square_mm,
  const IntrinsicsResult & intr, const Options & opts)
{
  if (static_cast<int>(samples.size()) < opts.min_handeye_samples) {
    throw std::runtime_error(fmt::format(
      "手眼标定有效样本数不足（当前 {} < 最少 {}）", samples.size(), opts.min_handeye_samples));
  }

  std::vector<double> yaws_deg, pitches_deg;
  yaws_deg.reserve(samples.size());
  pitches_deg.reserve(samples.size());
  for (const auto & s : samples) {
    yaws_deg.push_back(s.gimbal_ypr_deg[0]);
    pitches_deg.push_back(s.gimbal_ypr_deg[1]);
  }
  const double yaw_span = circular_angle_span_deg(yaws_deg);
  const double pitch_span = circular_angle_span_deg(pitches_deg);

  if (yaw_span < opts.min_yaw_span_deg || pitch_span < opts.min_pitch_span_deg) {
    std::string need_msg;
    if (yaw_span < opts.min_yaw_span_deg && pitch_span < opts.min_pitch_span_deg) {
      need_msg = "请同时增大左右转动云台 Yaw 与上下俯仰云台 Pitch 的角度范围";
    } else if (yaw_span < opts.min_yaw_span_deg) {
      need_msg = "请继续左右转动云台以增大 Yaw 覆盖跨度";
    } else {
      need_msg = "请继续上下俯仰转动云台以增大 Pitch 覆盖跨度";
    }
    throw std::runtime_error(fmt::format(
      "云台双轴旋转激励不足（防止 AX=XB 单轴退化拒绝写回）：当前 ΔYaw={:.2f}° (需 >= {:.1f}°), "
      "ΔPitch={:.2f}° (需 >= {:.1f}°) —— {}！",
      yaw_span, opts.min_yaw_span_deg, pitch_span, opts.min_pitch_span_deg, need_msg));
  }

  cv::Mat K_cv(3, 3, CV_64F);
  for (int i = 0; i < 9; ++i) {
    K_cv.at<double>(i / 3, i % 3) = intr.camera_matrix[static_cast<size_t>(i)];
  }
  cv::Mat D_cv(1, 5, CV_64F);
  for (int i = 0; i < 5; ++i) {
    D_cv.at<double>(0, i) = intr.distort_coeffs[static_cast<size_t>(i)];
  }

  const auto pts_std = build_centered_std_points(pattern_size, square_mm);

  std::vector<cv::Mat> rvecs, tvecs;
  std::vector<cv::Mat> R_world2gimbal_list, t_world2gimbal_list;
  std::vector<cv::Mat> R_gimbal2world_list, t_gimbal2world_list;
  std::vector<Eigen::Matrix3d> R_gimbal2world_eig_list;
  std::vector<Eigen::Vector3d> t_board2cam_m_list;

  double reproj_sum = 0.0;
  for (size_t idx = 0; idx < samples.size(); ++idx) {
    cv::Mat rvec_b, tvec_b;
    double err_px = 0.0;
    if (!solve_board_pnp_repo_frame(
          pts_std, samples[idx].corners, K_cv, D_cv, rvec_b, tvec_b, err_px)) {
      throw std::runtime_error(fmt::format("Stage 2 PnP failed on accepted sample #{}", idx + 1));
    }
    if (err_px > std::max(opts.max_error_px * 1.5, 2.5)) {
      throw std::runtime_error(fmt::format(
        "Stage 2 sample #{} PnP reprojection error {:.3f}px is abnormally high (check intrinsics)",
        idx + 1, err_px));
    }
    reproj_sum += err_px;

    const Eigen::Matrix3d R_g2w = samples[idx].R_gimbal2world;
    const Eigen::Matrix3d R_w2g = R_g2w.transpose();
    cv::Mat R_w2g_cv, R_g2w_cv;
    cv::eigen2cv(R_w2g, R_w2g_cv);
    cv::eigen2cv(R_g2w, R_g2w_cv);
    const cv::Mat zero_t = (cv::Mat_<double>(3, 1) << 0.0, 0.0, 0.0);

    rvecs.push_back(rvec_b);
    tvecs.push_back(tvec_b);
    R_world2gimbal_list.push_back(R_w2g_cv);
    t_world2gimbal_list.push_back(zero_t);
    R_gimbal2world_list.push_back(R_g2w_cv);
    t_gimbal2world_list.push_back(zero_t);
    R_gimbal2world_eig_list.push_back(R_g2w);
    t_board2cam_m_list.emplace_back(
      tvec_b.at<double>(0) * 1e-3, tvec_b.at<double>(1) * 1e-3, tvec_b.at<double>(2) * 1e-3);
  }

  // Primary solver: calibrateRobotWorldHandEye (aligned with calibrate_robotworld_handeye.cpp)
  cv::Mat R_world2board_cv, t_world2board_cv;
  cv::Mat R_gimbal2camera_cv, t_gimbal2camera_cv;
  cv::calibrateRobotWorldHandEye(
    rvecs, tvecs, R_world2gimbal_list, t_world2gimbal_list,
    R_world2board_cv, t_world2board_cv, R_gimbal2camera_cv, t_gimbal2camera_cv);
  t_gimbal2camera_cv /= 1e3;  // mm -> m
  t_world2board_cv /= 1e3;    // mm -> m

  cv::Mat R_camera2gimbal_cv, t_camera2gimbal_cv;
  cv::Mat R_board2world_cv, t_board2world_cv;
  cv::transpose(R_gimbal2camera_cv, R_camera2gimbal_cv);
  cv::transpose(R_world2board_cv, R_board2world_cv);
  t_camera2gimbal_cv = -R_camera2gimbal_cv * t_gimbal2camera_cv;
  t_board2world_cv = -R_board2world_cv * t_world2board_cv;

  Eigen::Matrix3d R_camera2gimbal_eig, R_board2world_eig;
  Eigen::Vector3d t_camera2gimbal_eig, t_board2world_eig;
  cv::cv2eigen(R_camera2gimbal_cv, R_camera2gimbal_eig);
  cv::cv2eigen(R_board2world_cv, R_board2world_eig);
  cv::cv2eigen(t_camera2gimbal_cv, t_camera2gimbal_eig);
  cv::cv2eigen(t_board2world_cv, t_board2world_eig);

  if (!R_camera2gimbal_eig.allFinite() || !t_camera2gimbal_eig.allFinite() ||
      !R_board2world_eig.allFinite() || !t_board2world_eig.allFinite()) {
    throw std::runtime_error("calibrateRobotWorldHandEye returned non-finite transform");
  }

  // Cross-validation via cv::calibrateHandEye (Park / Lie-group solver)
  cv::Mat R_he_cv, t_he_cv;
  cv::calibrateHandEye(
    R_gimbal2world_list, t_gimbal2world_list, rvecs, tvecs, R_he_cv, t_he_cv,
    cv::CALIB_HAND_EYE_PARK);
  Eigen::Matrix3d R_he_eig;
  cv::cv2eigen(R_he_cv, R_he_eig);
  const double rot_cross_deg = rotation_angle_deg(R_camera2gimbal_eig, R_he_eig);
  if (!std::isfinite(rot_cross_deg) || rot_cross_deg > kMaxHandEyeCrossCheckDeg) {
    throw std::runtime_error(fmt::format(
      "手眼旋转交叉校验不一致（RobotWorldHandEye vs HandEye 相差 {:.3f}° > {:.1f}°），"
      "请检查标定板是否固定不动及 R_gimbal2imubody 极性（原 YAML 未修改）",
      rot_cross_deg, kMaxHandEyeCrossCheckDeg));
  }

  // World-frame board origin scatter RMS check across all sampled frames
  std::vector<Eigen::Vector3d> p_world_list;
  p_world_list.reserve(samples.size());
  Eigen::Vector3d p_world_mean = Eigen::Vector3d::Zero();
  for (size_t k = 0; k < samples.size(); ++k) {
    const Eigen::Vector3d p_gimbal = R_camera2gimbal_eig * t_board2cam_m_list[k] + t_camera2gimbal_eig;
    const Eigen::Vector3d p_world = R_gimbal2world_eig_list[k] * p_gimbal;
    p_world_list.push_back(p_world);
    p_world_mean += p_world;
  }
  p_world_mean /= static_cast<double>(samples.size());

  double sq_sum = 0.0;
  for (const auto & pw : p_world_list) {
    sq_sum += (pw - p_world_mean).squaredNorm();
  }
  const double board_pos_rms_m = std::sqrt(sq_sum / static_cast<double>(samples.size()));
  if (!std::isfinite(board_pos_rms_m) || board_pos_rms_m > opts.max_board_pos_rms_m) {
    throw std::runtime_error(fmt::format(
      "世界系标定板位置标准差过大（board_pos_rms = {:.4f} m > 门限 {:.4f} m）！可能原因："
      "采样期间棋盘格发生移动、方格尺寸填错或 IMU 四元数极性异常（原 YAML 未修改）",
      board_pos_rms_m, opts.max_board_pos_rms_m));
  }

  // Diagnostic angles identical to calibrate_robotworld_handeye.cpp:185-200
  const Eigen::Matrix3d R_gimbal2ideal{{0, -1, 0}, {0, 0, -1}, {1, 0, 0}};
  const Eigen::Matrix3d R_camera2ideal = R_gimbal2ideal * R_camera2gimbal_eig;
  const Eigen::Vector3d camera_ypr_deg = tools::eulers(R_camera2ideal, 1, 0, 2) * kRadToDeg;
  const Eigen::Vector3d board_ypr_deg = tools::eulers(R_board2world_eig, 2, 1, 0) * kRadToDeg;
  const double distance_m = std::hypot(t_board2world_eig.x(), t_board2world_eig.y());

  HandEyeResult out;
  Eigen::Map<Eigen::Matrix<double, 3, 3, Eigen::RowMajor>>(out.R_camera2gimbal.data()) =
    R_camera2gimbal_eig;
  out.t_camera2gimbal = {
    t_camera2gimbal_eig.x(), t_camera2gimbal_eig.y(), t_camera2gimbal_eig.z()};
  out.camera_ypr_deg = camera_ypr_deg;
  out.board_ypr_deg = board_ypr_deg;
  out.board_distance_m = distance_m;
  out.board_pos_rms_m = board_pos_rms_m;
  out.rot_cross_check_deg = rot_cross_deg;
  out.mean_pnp_reproj_px = reproj_sum / static_cast<double>(samples.size());
  out.yaw_span_deg = yaw_span;
  out.pitch_span_deg = pitch_span;
  return out;
}

// ============================================================================
// Comment-Preserving Atomic YAML Updater (Intrinsics & Hand-Eye Extrinsics)
// ============================================================================

std::string format_double_clean(double v)
{
  if (std::abs(v) == 0.0) return "0";
  if (v == 1.0) return "1";
  if (v == -1.0) return "-1";
  return fmt::format("{:.15g}", v);
}

template <size_t N>
std::string format_flow_array(const std::array<double, N> & arr)
{
  std::string out = "[";
  for (size_t i = 0; i < N; ++i) {
    if (i > 0) out += ", ";
    out += format_double_clean(arr[i]);
  }
  out += "]";
  return out;
}

bool bracket_balanced_on_lines(
  const std::vector<std::string> & lines, size_t start_idx, size_t & end_idx)
{
  int depth = 0;
  bool saw_open = false;
  for (size_t i = start_idx; i < lines.size(); ++i) {
    const std::string & ln = lines[i];
    for (char ch : ln) {
      if (ch == '#') break;
      if (ch == '[') {
        ++depth;
        saw_open = true;
      } else if (ch == ']') {
        --depth;
        if (saw_open && depth <= 0) {
          end_idx = i;
          return true;
        }
      }
    }
    if (!saw_open) {
      size_t k = i + 1;
      while (k < lines.size()) {
        const std::string & next = lines[k];
        const auto first = next.find_first_not_of(" \t\r");
        if (first == std::string::npos) break;
        if (next[first] == '-') {
          ++k;
        } else {
          break;
        }
      }
      end_idx = k - 1;
      return true;
    }
  }
  end_idx = start_idx;
  return true;
}

void update_yaml_calibration_atomic(
  const fs::path & config_path, const std::optional<IntrinsicsResult> & intr_opt,
  const std::optional<HandEyeResult> & he_opt)
{
  if (!intr_opt && !he_opt) return;
  if (!fs::is_regular_file(config_path)) {
    throw std::runtime_error("Target YAML file does not exist: " + config_path.string());
  }

  const YAML::Node before_yaml = YAML::LoadFile(config_path.string());
  if (!before_yaml.IsMap()) {
    throw std::runtime_error("Target YAML root must be a map: " + config_path.string());
  }

  std::ifstream in(config_path, std::ios::binary);
  if (!in) throw std::runtime_error("Cannot read YAML file: " + config_path.string());
  const std::string content((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
  in.close();

  const bool crlf = content.find("\r\n") != std::string::npos;
  const std::string nl = crlf ? "\r\n" : "\n";

  std::vector<std::string> lines;
  {
    std::stringstream ss(content);
    std::string line;
    while (std::getline(ss, line)) {
      if (!line.empty() && line.back() == '\r') line.pop_back();
      lines.push_back(line);
    }
  }

  if (intr_opt) {
    const auto & cal = *intr_opt;
    const std::regex re_cam(R"(^(\s*)camera_matrix\s*:.*$)");
    const std::regex re_dist(R"(^(\s*)distort_coeffs\s*:.*$)");
    const std::regex re_err_comment(R"(^\s*#\s*重投影误差\s*[:：].*$)");

    const std::string err_line_base =
      fmt::format("# 重投影误差: {:.4f}px", cal.reprojection_error_px);
    const std::string cam_val = "camera_matrix: " + format_flow_array(cal.camera_matrix);
    const std::string dist_val = "distort_coeffs: " + format_flow_array(cal.distort_coeffs);

    bool replaced_cam = false;
    bool replaced_dist = false;

    for (size_t i = 0; i < lines.size(); ++i) {
      std::smatch m;
      if (!replaced_cam && std::regex_match(lines[i], m, re_cam)) {
        const std::string indent = m[1].str();
        size_t end_idx = i;
        bracket_balanced_on_lines(lines, i, end_idx);
        lines.erase(
          lines.begin() + static_cast<std::ptrdiff_t>(i + 1),
          lines.begin() + static_cast<std::ptrdiff_t>(end_idx + 1));
        lines[i] = indent + cam_val;
        if (i > 0 && std::regex_match(lines[i - 1], re_err_comment)) {
          lines[i - 1] = indent + err_line_base;
        } else {
          lines.insert(lines.begin() + static_cast<std::ptrdiff_t>(i), indent + err_line_base);
          ++i;
        }
        replaced_cam = true;
      }
    }

    for (size_t i = 0; i < lines.size(); ++i) {
      std::smatch m;
      if (!replaced_dist && std::regex_match(lines[i], m, re_dist)) {
        const std::string indent = m[1].str();
        size_t end_idx = i;
        bracket_balanced_on_lines(lines, i, end_idx);
        lines.erase(
          lines.begin() + static_cast<std::ptrdiff_t>(i + 1),
          lines.begin() + static_cast<std::ptrdiff_t>(end_idx + 1));
        lines[i] = indent + dist_val;
        replaced_dist = true;
      }
    }

    if (!replaced_cam) {
      if (!lines.empty() && !lines.back().empty()) lines.push_back("");
      lines.push_back(err_line_base);
      lines.push_back(cam_val);
    }
    if (!replaced_dist) {
      lines.push_back(dist_val);
    }
  }

  if (he_opt) {
    const auto & he = *he_opt;
    const std::regex re_rc2g(R"(^(\s*)R_camera2gimbal\s*:.*$)");
    const std::regex re_tc2g(R"(^(\s*)t_camera2gimbal\s*:.*$)");
    const std::regex re_he_diag(
      R"(^\s*#\s*(相机同理想情况的偏角|标定板到世界坐标系原点的水平距离|标定板同竖直摆放时的偏角)\s*[:：].*$)");

    const std::string c1_base = fmt::format(
      "# 相机同理想情况的偏角: yaw{:.2f} pitch{:.2f} roll{:.2f} degree",
      he.camera_ypr_deg[0], he.camera_ypr_deg[1], he.camera_ypr_deg[2]);
    const std::string c2_base =
      fmt::format("# 标定板到世界坐标系原点的水平距离: {:.2f} m", he.board_distance_m);
    const std::string c3_base = fmt::format(
      "# 标定板同竖直摆放时的偏角: yaw{:.2f} pitch{:.2f} roll{:.2f} degree",
      he.board_ypr_deg[0], he.board_ypr_deg[1], he.board_ypr_deg[2]);
    const std::string r_val = "R_camera2gimbal: " + format_flow_array(he.R_camera2gimbal);
    const std::string t_val = "t_camera2gimbal: " + format_flow_array(he.t_camera2gimbal);

    bool replaced_r = false;
    bool replaced_t = false;

    for (size_t i = 0; i < lines.size(); ++i) {
      std::smatch m;
      if (!replaced_r && std::regex_match(lines[i], m, re_rc2g)) {
        const std::string indent = m[1].str();
        size_t end_idx = i;
        bracket_balanced_on_lines(lines, i, end_idx);
        lines.erase(
          lines.begin() + static_cast<std::ptrdiff_t>(i + 1),
          lines.begin() + static_cast<std::ptrdiff_t>(end_idx + 1));
        lines[i] = indent + r_val;

        // Strip existing contiguous hand-eye diagnostic comments right above R_camera2gimbal
        while (i > 0 && std::regex_match(lines[i - 1], re_he_diag)) {
          lines.erase(lines.begin() + static_cast<std::ptrdiff_t>(i - 1));
          --i;
        }
        const std::array<std::string, 3> diag_lines = {
          indent + c1_base, indent + c2_base, indent + c3_base};
        lines.insert(
          lines.begin() + static_cast<std::ptrdiff_t>(i), diag_lines.begin(), diag_lines.end());
        i += diag_lines.size();
        replaced_r = true;
      }
    }

    for (size_t i = 0; i < lines.size(); ++i) {
      std::smatch m;
      if (!replaced_t && std::regex_match(lines[i], m, re_tc2g)) {
        const std::string indent = m[1].str();
        size_t end_idx = i;
        bracket_balanced_on_lines(lines, i, end_idx);
        lines.erase(
          lines.begin() + static_cast<std::ptrdiff_t>(i + 1),
          lines.begin() + static_cast<std::ptrdiff_t>(end_idx + 1));
        lines[i] = indent + t_val;
        replaced_t = true;
      }
    }

    if (!replaced_r) {
      if (!lines.empty() && !lines.back().empty()) lines.push_back("");
      lines.push_back(c1_base);
      lines.push_back(c2_base);
      lines.push_back(c3_base);
      lines.push_back(r_val);
    }
    if (!replaced_t) {
      lines.push_back(t_val);
    }
  }

  const fs::path parent = config_path.has_parent_path() ? config_path.parent_path() : fs::path(".");
  const fs::path tmp_path =
    parent / fmt::format(".{}.auto_calib_tmp.{}", config_path.filename().string(), ::getpid());

  struct TempGuard
  {
    fs::path p;
    bool active = true;
    ~TempGuard()
    {
      if (active && !p.empty()) {
        std::error_code ec;
        fs::remove(p, ec);
      }
    }
  } guard{tmp_path, true};

  {
    std::ofstream out(tmp_path, std::ios::binary | std::ios::trunc);
    if (!out) {
      throw std::runtime_error("Cannot open temporary YAML for atomic write: " + tmp_path.string());
    }
    for (const auto & ln : lines) {
      out << ln << nl;
    }
    out.flush();
    if (!out) throw std::runtime_error("Failed writing temporary YAML: " + tmp_path.string());
  }

  const YAML::Node after_yaml = YAML::LoadFile(tmp_path.string());
  if (!after_yaml.IsMap()) {
    throw std::runtime_error("Updated YAML validation failed: root is not a map");
  }

  if (intr_opt) {
    if (!after_yaml["camera_matrix"] || !after_yaml["distort_coeffs"]) {
      throw std::runtime_error("Updated YAML validation failed: missing camera_matrix/distort_coeffs");
    }
    const auto check_cm = after_yaml["camera_matrix"].as<std::vector<double>>();
    const auto check_dc = after_yaml["distort_coeffs"].as<std::vector<double>>();
    if (check_cm.size() != 9 || check_dc.size() != 5) {
      throw std::runtime_error("Updated YAML validation failed: unexpected intrinsics array length");
    }
    for (size_t i = 0; i < 9; ++i) {
      if (std::abs(check_cm[i] - intr_opt->camera_matrix[i]) > 1e-9) {
        throw std::runtime_error("Updated YAML camera_matrix mismatch on read-back");
      }
    }
    for (size_t i = 0; i < 5; ++i) {
      if (std::abs(check_dc[i] - intr_opt->distort_coeffs[i]) > 1e-9) {
        throw std::runtime_error("Updated YAML distort_coeffs mismatch on read-back");
      }
    }
  }

  if (he_opt) {
    if (!after_yaml["R_camera2gimbal"] || !after_yaml["t_camera2gimbal"]) {
      throw std::runtime_error(
        "Updated YAML validation failed: missing R_camera2gimbal/t_camera2gimbal");
    }
    const auto check_r = after_yaml["R_camera2gimbal"].as<std::vector<double>>();
    const auto check_t = after_yaml["t_camera2gimbal"].as<std::vector<double>>();
    if (check_r.size() != 9 || check_t.size() != 3) {
      throw std::runtime_error("Updated YAML validation failed: unexpected hand-eye array length");
    }
    for (size_t i = 0; i < 9; ++i) {
      if (std::abs(check_r[i] - he_opt->R_camera2gimbal[i]) > 1e-9) {
        throw std::runtime_error("Updated YAML R_camera2gimbal mismatch on read-back");
      }
    }
    for (size_t i = 0; i < 3; ++i) {
      if (std::abs(check_t[i] - he_opt->t_camera2gimbal[i]) > 1e-9) {
        throw std::runtime_error("Updated YAML t_camera2gimbal mismatch on read-back");
      }
    }
  }

  for (auto it = before_yaml.begin(); it != before_yaml.end(); ++it) {
    const std::string k = it->first.as<std::string>();
    if (!after_yaml[k]) {
      throw std::runtime_error("Updated YAML lost existing top-level key: " + k);
    }
  }

  std::error_code perm_ec;
  const auto orig_perms = fs::status(config_path, perm_ec).permissions();
  if (!perm_ec) {
    fs::permissions(tmp_path, orig_perms, perm_ec);
  }

  fs::rename(tmp_path, config_path);
  guard.active = false;
}

// ============================================================================
// GUI Preview Renderers (0.5x Resize) for Stage 1 & Stage 2
// ============================================================================

cv::Mat render_intrinsics_hud(
  const cv::Mat & raw_img, const cv::Size & pattern_size,
  const std::vector<cv::Point2f> & current_corners, bool detected,
  const StabilityTracker::Status & stab, double min_pose_dist,
  const std::vector<std::vector<cv::Point2f>> & accepted_samples,
  int target_samples, int min_samples, const std::string & stage_prefix, const std::string & hint)
{
  cv::Mat view = raw_img.clone();
  if (view.channels() == 1) {
    cv::cvtColor(view, view, cv::COLOR_GRAY2BGR);
  }

  for (const auto & sample : accepted_samples) {
    cv::Point2f c(0.0f, 0.0f);
    for (const auto & p : sample) c += p;
    c *= (1.0f / static_cast<float>(sample.size()));
    cv::circle(view, c, 7, cv::Scalar(60, 220, 60), -1, cv::LINE_AA);
    cv::circle(view, c, 9, cv::Scalar(15, 40, 15), 2, cv::LINE_AA);
  }

  if (detected && !current_corners.empty()) {
    cv::drawChessboardCorners(view, pattern_size, current_corners, true);
  }

  cv::Mat disp;
  cv::resize(view, disp, cv::Size(), 0.5, 0.5, cv::INTER_AREA);

  const int bar_h = 78;
  if (disp.rows > bar_h + 10 && disp.cols > 200) {
    cv::Mat roi = disp(cv::Rect(0, 0, disp.cols, bar_h));
    cv::Mat dark(roi.size(), roi.type(), cv::Scalar(20, 24, 30));
    cv::addWeighted(dark, 0.78, roi, 0.22, 0.0, roi);

    const std::string line1 = fmt::format(
      "{} Intrinsics {}x{} | Samples: {}/{} (min {}) | Streak: {}/{} | Shift: {}px",
      stage_prefix, pattern_size.width, pattern_size.height, accepted_samples.size(),
      target_samples, min_samples, stab.streak, kRequiredStableFrames,
      std::isfinite(stab.shift_px) ? fmt::format("{:.2f}", stab.shift_px) : std::string("N/A"));
    const std::string line2 = fmt::format(
      "PoseDist: {} (need >= {:.2f}) | {} | [c]=solve [q]=abort",
      std::isfinite(min_pose_dist) ? fmt::format("{:.3f}", min_pose_dist) : std::string("INF"),
      kMinPoseFeatureDist, hint);

    const cv::Scalar c1 = stab.stable ? cv::Scalar(100, 255, 120) : cv::Scalar(235, 240, 245);
    cv::putText(disp, line1, cv::Point(12, 28), cv::FONT_HERSHEY_SIMPLEX, 0.50, c1, 1, cv::LINE_AA);
    cv::putText(
      disp, line2, cv::Point(12, 58), cv::FONT_HERSHEY_SIMPLEX, 0.47, cv::Scalar(120, 220, 255), 1,
      cv::LINE_AA);
  }
  return disp;
}

cv::Mat render_handeye_hud(
  const cv::Mat & raw_img, const cv::Size & pattern_size,
  const std::vector<cv::Point2f> & current_corners, bool detected,
  const HandEyeStabilityTracker::Status & stab, const Eigen::Vector3d & ypr_deg,
  double min_gimbal_step, double yaw_span, double pitch_span,
  const std::vector<HandEyeSample> & accepted, const Options & opts,
  const std::string & stage_prefix, const std::string & hint)
{
  cv::Mat view = raw_img.clone();
  if (view.channels() == 1) {
    cv::cvtColor(view, view, cv::COLOR_GRAY2BGR);
  }

  if (detected && !current_corners.empty()) {
    cv::drawChessboardCorners(view, pattern_size, current_corners, true);
    // Highlight canonical origin corner[0] in bright cyan so 180-deg lock is visually obvious
    cv::circle(view, current_corners[0], 11, cv::Scalar(255, 255, 0), 2, cv::LINE_AA);
  }

  cv::Mat disp;
  cv::resize(view, disp, cv::Size(), 0.5, 0.5, cv::INTER_AREA);

  const int bar_h = 104;
  if (disp.rows > bar_h + 10 && disp.cols > 200) {
    cv::Mat roi = disp(cv::Rect(0, 0, disp.cols, bar_h));
    cv::Mat dark(roi.size(), roi.type(), cv::Scalar(24, 20, 32));
    cv::addWeighted(dark, 0.80, roi, 0.20, 0.0, roi);

    const std::string line1 = fmt::format(
      "{} Hand-Eye (FIX BOARD, MOVE GIMBAL) | Samples: {}/{} (min {}) | Streak: {}/{}",
      stage_prefix, accepted.size(), opts.handeye_samples, opts.min_handeye_samples, stab.streak,
      kRequiredStableFrames);
    const std::string line2 = fmt::format(
      "Gimbal YPR: ({:+.1f}, {:+.1f}, {:+.1f}) deg | Span dYaw={:.1f}/{:.0f} deg, dPitch={:.1f}/{:.0f} deg",
      ypr_deg[0], ypr_deg[1], ypr_deg[2], yaw_span, opts.min_yaw_span_deg, pitch_span,
      opts.min_pitch_span_deg);
    const std::string line3 = fmt::format(
      "Shift: {}px | dIMU: {} deg | Step: {} deg | {}",
      std::isfinite(stab.shift_px) ? fmt::format("{:.2f}", stab.shift_px) : std::string("N/A"),
      std::isfinite(stab.imu_step_deg) ? fmt::format("{:.3f}", stab.imu_step_deg)
                                       : std::string("N/A"),
      std::isfinite(min_gimbal_step) ? fmt::format("{:.1f}", min_gimbal_step) : std::string("INF"),
      hint);

    const bool spans_ok =
      (yaw_span >= opts.min_yaw_span_deg) && (pitch_span >= opts.min_pitch_span_deg);
    const cv::Scalar c1 = stab.stable ? cv::Scalar(100, 255, 120) : cv::Scalar(235, 240, 245);
    const cv::Scalar c2 = spans_ok ? cv::Scalar(120, 255, 160) : cv::Scalar(90, 215, 255);
    cv::putText(disp, line1, cv::Point(12, 26), cv::FONT_HERSHEY_SIMPLEX, 0.49, c1, 1, cv::LINE_AA);
    cv::putText(disp, line2, cv::Point(12, 56), cv::FONT_HERSHEY_SIMPLEX, 0.48, c2, 1, cv::LINE_AA);
    cv::putText(
      disp, line3, cv::Point(12, 86), cv::FONT_HERSHEY_SIMPLEX, 0.46, cv::Scalar(180, 225, 255), 1,
      cv::LINE_AA);
  }
  return disp;
}

// ============================================================================
// Offline Directory Calibration Helpers (Intrinsics, Hand-Eye, All)
// ============================================================================

std::vector<fs::path> list_sorted_images(const fs::path & dir)
{
  if (!fs::is_directory(dir)) {
    throw std::runtime_error("Image directory does not exist: " + dir.string());
  }
  std::vector<fs::path> files;
  for (const auto & entry : fs::directory_iterator(dir)) {
    if (!entry.is_regular_file()) continue;
    std::string ext = entry.path().extension().string();
    std::transform(ext.begin(), ext.end(), ext.begin(), [](unsigned char c) {
      return static_cast<char>(std::tolower(c));
    });
    if (ext == ".png" || ext == ".jpg" || ext == ".jpeg" || ext == ".bmp") {
      files.push_back(entry.path());
    }
  }
  std::sort(files.begin(), files.end(), [](const fs::path & a, const fs::path & b) {
    int ia = 0, ib = 0;
    const std::string sa = a.stem().string();
    const std::string sb = b.stem().string();
    if (parse_int_strict(sa, ia) && parse_int_strict(sb, ib) && ia != ib) {
      return ia < ib;
    }
    return a.filename().string() < b.filename().string();
  });
  return files;
}

bool read_quaternion_wxyz_file(const fs::path & txt_path, Eigen::Quaterniond & q_out)
{
  std::ifstream in(txt_path);
  if (!in) return false;
  double w = 0.0, x = 0.0, y = 0.0, z = 0.0;
  if (!(in >> w >> x >> y >> z)) return false;
  if (!std::isfinite(w) || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) {
    return false;
  }
  const Eigen::Quaterniond q(w, x, y, z);
  if (q.norm() < 1e-6) return false;
  q_out = q.normalized();
  return true;
}

void write_quaternion_wxyz_file(const fs::path & txt_path, const Eigen::Quaterniond & q)
{
  std::ofstream out(txt_path);
  const Eigen::Quaterniond qn = q.normalized();
  out << fmt::format("{:.15g} {:.15g} {:.15g} {:.15g}\n", qn.w(), qn.x(), qn.y(), qn.z());
}

IntrinsicsResult collect_and_solve_offline_intrinsics(
  const Options & opts, const fs::path & img_dir, const fs::path & save_dir)
{
  const auto image_files = list_sorted_images(img_dir);
  if (image_files.empty()) {
    throw std::runtime_error("No image files found in " + img_dir.string());
  }

  const cv::Size pattern_size(opts.cols, opts.rows);
  cv::Size img_size;
  std::vector<std::vector<cv::Point2f>> accepted_corners;
  std::vector<PoseFeature> accepted_features;

  if (!save_dir.empty()) {
    fs::create_directories(save_dir);
  }

  for (const auto & img_path : image_files) {
    if (static_cast<int>(accepted_corners.size()) >= opts.samples) break;
    cv::Mat img = cv::imread(img_path.string(), cv::IMREAD_COLOR);
    if (img.empty()) continue;
    if (img_size.empty()) {
      img_size = img.size();
    } else if (img.size() != img_size) {
      tools::logger()->warn(
        "[auto_calibrate] Skipping {} due to mismatched resolution {}x{}",
        img_path.filename().string(), img.cols, img.rows);
      continue;
    }

    std::vector<cv::Point2f> corners;
    if (!detect_chessboard(img, pattern_size, corners)) {
      tools::logger()->info("[intrinsics skip-miss] {}", img_path.filename().string());
      continue;
    }

    const PoseFeature feat = compute_pose_feature(corners, pattern_size, img_size);
    const double min_dist = min_distance_to_existing(feat, accepted_features);
    if (min_dist < kMinPoseFeatureDist) {
      tools::logger()->info(
        "[intrinsics skip-dup ] {} (pose_dist={:.3f} < {:.3f})", img_path.filename().string(),
        min_dist, kMinPoseFeatureDist);
      continue;
    }

    accepted_corners.push_back(corners);
    accepted_features.push_back(feat);
    tools::logger()->info(
      "[intrinsics accepted {}/{}] {} (pose_dist={})", accepted_corners.size(), opts.samples,
      img_path.filename().string(),
      std::isfinite(min_dist) ? fmt::format("{:.3f}", min_dist) : std::string("first"));

    if (!save_dir.empty()) {
      cv::imwrite((save_dir / fmt::format("{:03d}.png", accepted_corners.size())).string(), img);
    }
  }

  if (static_cast<int>(accepted_corners.size()) < opts.min_samples) {
    throw std::runtime_error(fmt::format(
      "Accepted {} diverse intrinsic samples from {}, fewer than --min-samples={}",
      accepted_corners.size(), img_dir.string(), opts.min_samples));
  }

  return solve_intrinsics(
    accepted_corners, pattern_size, opts.square_mm, img_size, opts.max_error_px);
}

HandEyeResult collect_and_solve_offline_handeye(
  const Options & opts, const IntrinsicsResult & intr, const Eigen::Matrix3d & R_gimbal2imubody,
  const fs::path & img_dir, const fs::path & save_dir)
{
  const auto image_files = list_sorted_images(img_dir);
  if (image_files.empty()) {
    throw std::runtime_error("No image files found in " + img_dir.string());
  }

  const cv::Size pattern_size(opts.cols, opts.rows);
  std::vector<HandEyeSample> accepted;
  std::vector<Eigen::Matrix3d> accepted_R;

  if (!save_dir.empty()) {
    fs::create_directories(save_dir);
  }

  for (const auto & img_path : image_files) {
    if (static_cast<int>(accepted.size()) >= opts.handeye_samples) break;
    const fs::path q_path = img_path.parent_path() / (img_path.stem().string() + ".txt");
    Eigen::Quaterniond q;
    if (!read_quaternion_wxyz_file(q_path, q)) {
      tools::logger()->info(
        "[handeye skip-no-q ] {} (missing or invalid {})", img_path.filename().string(),
        q_path.filename().string());
      continue;
    }

    cv::Mat img = cv::imread(img_path.string(), cv::IMREAD_COLOR);
    if (img.empty()) continue;

    std::vector<cv::Point2f> corners;
    if (!detect_chessboard_raw(img, pattern_size, corners)) {
      tools::logger()->info("[handeye skip-miss ] {}", img_path.filename().string());
      continue;
    }

    const Eigen::Matrix3d R_g2w = compute_R_gimbal2world(R_gimbal2imubody, q);
    const Eigen::Vector3d ypr_deg = tools::eulers(R_g2w, 2, 1, 0) * kRadToDeg;
    canonicalize_handeye_corners(corners, pattern_size, ypr_deg[2]);

    const double min_step = min_gimbal_angle_to_existing(R_g2w, accepted_R);
    if (min_step < opts.min_gimbal_step_deg) {
      tools::logger()->info(
        "[handeye skip-dup  ] {} (gimbal_step={:.2f} deg < {:.2f} deg)",
        img_path.filename().string(), min_step, opts.min_gimbal_step_deg);
      continue;
    }

    accepted.push_back(HandEyeSample{corners, q, R_g2w, ypr_deg});
    accepted_R.push_back(R_g2w);
    tools::logger()->info(
      "[handeye accepted {}/{}] {} | gimbal YPR=({:+.2f}, {:+.2f}, {:+.2f}) deg, step={}",
      accepted.size(), opts.handeye_samples, img_path.filename().string(), ypr_deg[0], ypr_deg[1],
      ypr_deg[2],
      std::isfinite(min_step) ? fmt::format("{:.2f} deg", min_step) : std::string("first"));

    if (!save_dir.empty()) {
      cv::imwrite((save_dir / fmt::format("{:03d}.png", accepted.size())).string(), img);
      write_quaternion_wxyz_file(save_dir / fmt::format("{:03d}.txt", accepted.size()), q);
    }
  }

  return solve_handeye_extrinsics(accepted, pattern_size, opts.square_mm, intr, opts);
}

int run_offline_mode(const Options & opts)
{
  const fs::path cfg(opts.config_path);
  if (!fs::is_regular_file(cfg)) {
    tools::logger()->error("[auto_calibrate] Config file not found: {}", opts.config_path);
    return 1;
  }

  const fs::path intr_dir(opts.images_dir);
  const fs::path he_dir =
    opts.handeye_images_dir.empty() ? intr_dir : fs::path(opts.handeye_images_dir);

  const fs::path save_intr_dir =
    opts.save_images_dir.empty()
      ? fs::path()
      : (opts.mode == CalibMode::All ? fs::path(opts.save_images_dir) / "intrinsics"
                                     : fs::path(opts.save_images_dir));
  const fs::path save_he_dir =
    opts.save_images_dir.empty()
      ? fs::path()
      : (opts.mode == CalibMode::All ? fs::path(opts.save_images_dir) / "handeye"
                                     : fs::path(opts.save_images_dir));

  std::optional<IntrinsicsResult> intr_res;
  if (opts.mode == CalibMode::All || opts.mode == CalibMode::Intrinsics) {
    intr_res = collect_and_solve_offline_intrinsics(opts, intr_dir, save_intr_dir);
    update_yaml_calibration_atomic(cfg, intr_res, std::nullopt);
    tools::logger()->info(
      "[auto_calibrate] Stage 1 Intrinsics SUCCESS! Updated '{}' (mean reproj error = {:.4f}px)",
      opts.config_path, intr_res->reprojection_error_px);
    tools::logger()->info("  camera_matrix : {}", format_flow_array(intr_res->camera_matrix));
    tools::logger()->info("  distort_coeffs: {}", format_flow_array(intr_res->distort_coeffs));
  }

  if (opts.mode == CalibMode::All || opts.mode == CalibMode::HandEye) {
    if (!intr_res) {
      intr_res = load_existing_intrinsics(cfg);
    }
    const Eigen::Matrix3d R_g2i = load_R_gimbal2imubody(cfg);
    const HandEyeResult he_res =
      collect_and_solve_offline_handeye(opts, *intr_res, R_g2i, he_dir, save_he_dir);
    update_yaml_calibration_atomic(cfg, std::nullopt, he_res);
    tools::logger()->info(
      "[auto_calibrate] Stage 2 Hand-Eye SUCCESS! Updated '{}' | dYaw={:.1f} deg, dPitch={:.1f} deg, "
      "board_rms={:.4f}m, cross_check={:.3f} deg",
      opts.config_path, he_res.yaw_span_deg, he_res.pitch_span_deg, he_res.board_pos_rms_m,
      he_res.rot_cross_check_deg);
    tools::logger()->info("  R_camera2gimbal: {}", format_flow_array(he_res.R_camera2gimbal));
    tools::logger()->info("  t_camera2gimbal: {}", format_flow_array(he_res.t_camera2gimbal));
  }
  return 0;
}

// ============================================================================
// Live Hardware Calibration Workflow (Stage 1 Intrinsics -> Stage 2 Hand-Eye)
// ============================================================================

std::optional<IntrinsicsResult> run_live_intrinsics_stage(
  io::Camera & camera, tools::Exiter & exiter, const Options & opts, const fs::path & save_dir,
  bool & window_open)
{
  if (!save_dir.empty()) {
    fs::create_directories(save_dir);
  }

  const std::string stage_prefix = (opts.mode == CalibMode::All) ? "[Stage 1/2]" : "[Intrinsics]";
  tools::logger()->info(
    "[auto_calibrate] {} 【阶段 1：相机内参自动采样】请手持棋盘格（{}x{} 内角点）在视场四角与中央移动并做 "
    "20°~45° 倾斜，每次拿稳约 0.3s 自动抓拍（目标 {} 帧）...",
    stage_prefix, opts.cols, opts.rows, opts.samples);

  StabilityTracker stability;
  const cv::Size pattern_size(opts.cols, opts.rows);
  cv::Size img_size;
  std::vector<std::vector<cv::Point2f>> accepted_corners;
  std::vector<PoseFeature> accepted_features;
  auto last_accept_time = std::chrono::steady_clock::time_point{};
  auto last_status_log = std::chrono::steady_clock::now();

  while (!exiter.exit()) {
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    camera.read(img, ts);
    if (img.empty()) continue;
    if (img_size.empty()) img_size = img.size();

    std::vector<cv::Point2f> corners;
    const bool detected = detect_chessboard(img, pattern_size, corners);
    const auto stab = stability.update(detected, corners);

    double min_pose_dist = std::numeric_limits<double>::infinity();
    std::string hint = "Move/tilt chessboard into view";

    if (detected) {
      const PoseFeature feat = compute_pose_feature(corners, pattern_size, img_size);
      min_pose_dist = min_distance_to_existing(feat, accepted_features);
      const auto now = std::chrono::steady_clock::now();
      const bool cooldown_ok =
        (last_accept_time == std::chrono::steady_clock::time_point{}) ||
        (std::chrono::duration<double>(now - last_accept_time).count() >= kMinSampleIntervalSec);

      if (!stab.stable) {
        hint = "Hold board steady (~0.3s)...";
      } else if (min_pose_dist < kMinPoseFeatureDist) {
        hint = "Move or tilt board (20~45 deg) to a new pose";
      } else if (!cooldown_ok) {
        hint = "Cooldown...";
      } else {
        accepted_corners.push_back(corners);
        accepted_features.push_back(feat);
        last_accept_time = now;
        stability.reset_after_capture();
        hint = "CAPTURED!";

        tools::logger()->info(
          "[auto_calibrate] {} Captured {} / {} (shift={:.2f}px, pose_dist={})", stage_prefix,
          accepted_corners.size(), opts.samples, stab.shift_px,
          std::isfinite(min_pose_dist) ? fmt::format("{:.3f}", min_pose_dist) : std::string("first"));

        if (!save_dir.empty()) {
          cv::imwrite((save_dir / fmt::format("{:03d}.png", accepted_corners.size())).string(), img);
        }

        if (static_cast<int>(accepted_corners.size()) >= opts.samples) {
          tools::logger()->info(
            "[auto_calibrate] {} Reached {} samples! Solving intrinsics...", stage_prefix,
            opts.samples);
          break;
        }
      }
    }

    const auto now = std::chrono::steady_clock::now();
    if (opts.headless && now - last_status_log >= 2s) {
      tools::logger()->info(
        "[auto_calibrate] {} Progress: {}/{} | detected={} | {}", stage_prefix,
        accepted_corners.size(), opts.samples, detected ? "yes" : "no", hint);
      last_status_log = now;
    }

    if (!opts.headless) {
      cv::Mat disp = render_intrinsics_hud(
        img, pattern_size, corners, detected, stab, min_pose_dist, accepted_corners, opts.samples,
        opts.min_samples, stage_prefix, hint);
      window_open = true;
      cv::imshow("auto_calibrate_camera", disp);
      const int key = cv::waitKey(1) & 0xFF;
      if (key == 'q' || key == 27) {
        tools::logger()->warn("[auto_calibrate] Aborted by user key; YAML NOT modified.");
        return std::nullopt;
      }
      if (key == 'c') {
        if (static_cast<int>(accepted_corners.size()) >= opts.min_samples) {
          tools::logger()->info(
            "[auto_calibrate] Early intrinsic solve requested with {} samples.",
            accepted_corners.size());
          break;
        } else {
          tools::logger()->warn(
            "[auto_calibrate] Need >= {} samples before pressing 'c' (current: {}).",
            opts.min_samples, accepted_corners.size());
        }
      }
    }
  }

  if (static_cast<int>(accepted_corners.size()) < opts.min_samples) {
    tools::logger()->error(
      "[auto_calibrate] Interrupted with {}/{} minimum intrinsic samples; YAML NOT modified.",
      accepted_corners.size(), opts.min_samples);
    return std::nullopt;
  }

  return solve_intrinsics(
    accepted_corners, pattern_size, opts.square_mm, img_size, opts.max_error_px);
}

std::optional<HandEyeResult> run_live_handeye_stage(
  io::Camera & camera, io::Gimbal & gimbal, tools::Exiter & exiter, const Options & opts,
  const IntrinsicsResult & intr, const Eigen::Matrix3d & R_gimbal2imubody,
  const fs::path & save_dir, bool run_prep_countdown, bool & window_open)
{
  if (!save_dir.empty()) {
    fs::create_directories(save_dir);
  }

  const std::string stage_prefix = (opts.mode == CalibMode::All) ? "[Stage 2/2]" : "[HandEye]";
  const cv::Size pattern_size(opts.cols, opts.rows);

  tools::logger()->info(
    "================================================================================");
  tools::logger()->info(
    "[auto_calibrate] {} 【阶段 2/2：手眼外参采样】请将棋盘格【固定摆放不动】，"
    "缓慢转动云台覆盖不同 Yaw (>= {:.1f}°) 与 Pitch (>= {:.1f}°) 角度并停稳约 0.3s 自动抓拍（目标 {} 帧）！",
    stage_prefix, opts.min_yaw_span_deg, opts.min_pitch_span_deg, opts.handeye_samples);
  tools::logger()->info(
    "================================================================================");

  // Optional preparation countdown after Stage 1 so operator can place the board stationary
  if (run_prep_countdown && opts.prep_sec > 0.0) {
    const auto prep_start = std::chrono::steady_clock::now();
    while (!exiter.exit()) {
      const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - prep_start).count();
      if (elapsed >= opts.prep_sec) break;

      cv::Mat img;
      std::chrono::steady_clock::time_point ts;
      camera.read(img, ts);
      if (img.empty()) continue;
      const Eigen::Quaterniond q = gimbal.q(ts);
      const Eigen::Matrix3d R_g2w = compute_R_gimbal2world(R_gimbal2imubody, q);
      const Eigen::Vector3d ypr_deg = tools::eulers(R_g2w, 2, 1, 0) * kRadToDeg;

      if (!opts.headless) {
        std::vector<cv::Point2f> corners;
        const bool det = detect_chessboard_raw(img, pattern_size, corners);
        if (det) canonicalize_handeye_corners(corners, pattern_size, ypr_deg[2]);
        const HandEyeStabilityTracker::Status prep_stab{0, 0.0, 0.0, false};
        const std::vector<HandEyeSample> empty_samples;
        const std::string countdown_hint = fmt::format(
          "PREP {:.1f}s: FIX CHESSBOARD STILL NOW! (Stage 1 intrinsics already saved)",
          std::max(0.0, opts.prep_sec - elapsed));
        cv::Mat disp = render_handeye_hud(
          img, pattern_size, corners, det, prep_stab, ypr_deg,
          std::numeric_limits<double>::infinity(), 0.0, 0.0, empty_samples, opts, stage_prefix,
          countdown_hint);
        window_open = true;
        cv::imshow("auto_calibrate_camera", disp);
        const int key = cv::waitKey(1) & 0xFF;
        if (key == 'q' || key == 27) {
          tools::logger()->warn("[auto_calibrate] Stage 2 aborted during countdown.");
          return std::nullopt;
        }
      }
    }
  }

  HandEyeStabilityTracker stability;
  std::vector<HandEyeSample> accepted;
  std::vector<Eigen::Matrix3d> accepted_R;
  std::vector<double> yaws_deg, pitches_deg;
  auto last_accept_time = std::chrono::steady_clock::time_point{};
  auto last_status_log = std::chrono::steady_clock::now();

  while (!exiter.exit()) {
    cv::Mat img;
    std::chrono::steady_clock::time_point ts;
    camera.read(img, ts);
    if (img.empty()) continue;

    const Eigen::Quaterniond q = gimbal.q(ts);
    const Eigen::Matrix3d R_g2w = compute_R_gimbal2world(R_gimbal2imubody, q);
    const Eigen::Vector3d ypr_deg = tools::eulers(R_g2w, 2, 1, 0) * kRadToDeg;

    std::vector<cv::Point2f> corners;
    const bool detected = detect_chessboard_raw(img, pattern_size, corners);
    if (detected) {
      canonicalize_handeye_corners(corners, pattern_size, ypr_deg[2]);
    }
    const auto stab = stability.update(detected, corners, q);

    const double yaw_span = circular_angle_span_deg(yaws_deg);
    const double pitch_span = circular_angle_span_deg(pitches_deg);
    double min_step = std::numeric_limits<double>::infinity();
    std::string hint = "Keep fixed chessboard in view";

    if (detected) {
      min_step = min_gimbal_angle_to_existing(R_g2w, accepted_R);
      const auto now = std::chrono::steady_clock::now();
      const bool cooldown_ok =
        (last_accept_time == std::chrono::steady_clock::time_point{}) ||
        (std::chrono::duration<double>(now - last_accept_time).count() >= kMinSampleIntervalSec);

      if (!stab.stable) {
        hint = "Hold GIMBAL & BOARD steady (~0.3s)...";
      } else if (min_step < opts.min_gimbal_step_deg) {
        if (yaw_span < opts.min_yaw_span_deg) {
          hint = "Rotate GIMBAL LEFT/RIGHT (need more Yaw)";
        } else if (pitch_span < opts.min_pitch_span_deg) {
          hint = "Tilt GIMBAL UP/DOWN (need more Pitch)";
        } else {
          hint = fmt::format("Rotate gimbal >= {:.1f} deg to new pose", opts.min_gimbal_step_deg);
        }
      } else if (!cooldown_ok) {
        hint = "Cooldown...";
      } else {
        accepted.push_back(HandEyeSample{corners, q, R_g2w, ypr_deg});
        accepted_R.push_back(R_g2w);
        yaws_deg.push_back(ypr_deg[0]);
        pitches_deg.push_back(ypr_deg[1]);
        last_accept_time = now;
        stability.reset_after_capture();
        hint = "CAPTURED!";

        const double new_yaw_span = circular_angle_span_deg(yaws_deg);
        const double new_pitch_span = circular_angle_span_deg(pitches_deg);

        tools::logger()->info(
          "[auto_calibrate] {} Captured {} / {} | YPR=({:+.1f}, {:+.1f}, {:+.1f}) deg | "
          "dYaw={:.1f} deg, dPitch={:.1f} deg",
          stage_prefix, accepted.size(), opts.handeye_samples, ypr_deg[0], ypr_deg[1], ypr_deg[2],
          new_yaw_span, new_pitch_span);

        if (!save_dir.empty()) {
          cv::imwrite((save_dir / fmt::format("{:03d}.png", accepted.size())).string(), img);
          write_quaternion_wxyz_file(save_dir / fmt::format("{:03d}.txt", accepted.size()), q);
        }

        if (static_cast<int>(accepted.size()) >= opts.handeye_samples) {
          if (new_yaw_span >= opts.min_yaw_span_deg && new_pitch_span >= opts.min_pitch_span_deg) {
            tools::logger()->info(
              "[auto_calibrate] {} Reached {} samples with dYaw={:.1f} deg, dPitch={:.1f} deg! "
              "Solving hand-eye extrinsics...",
              stage_prefix, accepted.size(), new_yaw_span, new_pitch_span);
            break;
          } else {
            tools::logger()->warn(
              "[auto_calibrate] {} 已采满 {} 帧，但双轴张角尚未达标（当前 dYaw={:.1f}°/{:.1f}°, "
              "dPitch={:.1f}°/{:.1f}°），请继续转动缺失轴向补采 1~2 帧！",
              stage_prefix, accepted.size(), new_yaw_span, opts.min_yaw_span_deg, new_pitch_span,
              opts.min_pitch_span_deg);
          }
        }
      }
    }

    const auto now = std::chrono::steady_clock::now();
    if (opts.headless && now - last_status_log >= 2s) {
      tools::logger()->info(
        "[auto_calibrate] {} Progress: {}/{} | YPR=({:+.1f},{:+.1f},{:+.1f}) | "
        "dYaw={:.1f} deg, dPitch={:.1f} deg | {}",
        stage_prefix, accepted.size(), opts.handeye_samples, ypr_deg[0], ypr_deg[1], ypr_deg[2],
        circular_angle_span_deg(yaws_deg), circular_angle_span_deg(pitches_deg), hint);
      last_status_log = now;
    }

    if (!opts.headless) {
      cv::Mat disp = render_handeye_hud(
        img, pattern_size, corners, detected, stab, ypr_deg, min_step,
        circular_angle_span_deg(yaws_deg), circular_angle_span_deg(pitches_deg), accepted, opts,
        stage_prefix, hint);
      window_open = true;
      cv::imshow("auto_calibrate_camera", disp);
      const int key = cv::waitKey(1) & 0xFF;
      if (key == 'q' || key == 27) {
        tools::logger()->warn("[auto_calibrate] Stage 2 aborted by user key; hand-eye NOT modified.");
        return std::nullopt;
      }
      if (key == 'c') {
        const double cur_ys = circular_angle_span_deg(yaws_deg);
        const double cur_ps = circular_angle_span_deg(pitches_deg);
        if (static_cast<int>(accepted.size()) < opts.min_handeye_samples) {
          tools::logger()->warn(
            "[auto_calibrate] Need >= {} hand-eye samples before pressing 'c' (current: {}).",
            opts.min_handeye_samples, accepted.size());
        } else if (cur_ys < opts.min_yaw_span_deg || cur_ps < opts.min_pitch_span_deg) {
          tools::logger()->warn(
            "[auto_calibrate] 双轴张角不足（dYaw={:.1f}°/{:.1f}°, dPitch={:.1f}°/{:.1f}°），"
            "请先补足缺失轴向姿态再按 'c'！",
            cur_ys, opts.min_yaw_span_deg, cur_ps, opts.min_pitch_span_deg);
        } else {
          tools::logger()->info(
            "[auto_calibrate] Early hand-eye solve requested with {} samples.", accepted.size());
          break;
        }
      }
    }
  }

  if (static_cast<int>(accepted.size()) < opts.min_handeye_samples) {
    tools::logger()->error(
      "[auto_calibrate] Interrupted with {}/{} minimum hand-eye samples; hand-eye NOT modified.",
      accepted.size(), opts.min_handeye_samples);
    return std::nullopt;
  }

  return solve_handeye_extrinsics(accepted, pattern_size, opts.square_mm, intr, opts);
}

int run_live_mode(const Options & opts)
{
  const fs::path cfg(opts.config_path);
  if (!fs::is_regular_file(cfg)) {
    tools::logger()->error("[auto_calibrate] Config file not found: {}", opts.config_path);
    return 1;
  }

  const fs::path save_intr_dir =
    opts.save_images_dir.empty()
      ? fs::path()
      : (opts.mode == CalibMode::All ? fs::path(opts.save_images_dir) / "intrinsics"
                                     : fs::path(opts.save_images_dir));
  const fs::path save_he_dir =
    opts.save_images_dir.empty()
      ? fs::path()
      : (opts.mode == CalibMode::All ? fs::path(opts.save_images_dir) / "handeye"
                                     : fs::path(opts.save_images_dir));

  tools::Exiter exiter;
  bool window_open = false;
  struct WindowGuard
  {
    bool & open;
    ~WindowGuard()
    {
      if (open) cv::destroyAllWindows();
    }
  } win_guard{window_open};

  io::Camera camera(opts.config_path);

  std::optional<IntrinsicsResult> intr_res;
  if (opts.mode == CalibMode::All || opts.mode == CalibMode::Intrinsics) {
    intr_res = run_live_intrinsics_stage(camera, exiter, opts, save_intr_dir, window_open);
    if (!intr_res) return 1;
    // Atomically persist Stage 1 intrinsics immediately so Stage 2 interruption never loses it!
    update_yaml_calibration_atomic(cfg, intr_res, std::nullopt);
    tools::logger()->info(
      "[auto_calibrate] Stage 1 Intrinsics SAVED to '{}' (reproj error = {:.4f}px)",
      opts.config_path, intr_res->reprojection_error_px);
    tools::logger()->info("  camera_matrix : {}", format_flow_array(intr_res->camera_matrix));
    tools::logger()->info("  distort_coeffs: {}", format_flow_array(intr_res->distort_coeffs));
  }

  if (opts.mode == CalibMode::All || opts.mode == CalibMode::HandEye) {
    if (!intr_res) {
      intr_res = load_existing_intrinsics(cfg);
    }
    const Eigen::Matrix3d R_g2i = load_R_gimbal2imubody(cfg);
    io::Gimbal gimbal(opts.config_path);
    const bool need_countdown = (opts.mode == CalibMode::All);
    const auto he_res = run_live_handeye_stage(
      camera, gimbal, exiter, opts, *intr_res, R_g2i, save_he_dir, need_countdown, window_open);
    if (!he_res) return 1;
    update_yaml_calibration_atomic(cfg, std::nullopt, he_res);
    tools::logger()->info(
      "[auto_calibrate] Stage 2 Hand-Eye SAVED to '{}' (dYaw={:.1f} deg, dPitch={:.1f} deg, "
      "board_dist={:.2f}m, board_rms={:.4f}m, cross_check={:.3f} deg)",
      opts.config_path, he_res->yaw_span_deg, he_res->pitch_span_deg, he_res->board_distance_m,
      he_res->board_pos_rms_m, he_res->rot_cross_check_deg);
    tools::logger()->info("  R_camera2gimbal: {}", format_flow_array(he_res->R_camera2gimbal));
    tools::logger()->info("  t_camera2gimbal: {}", format_flow_array(he_res->t_camera2gimbal));
  }

  return 0;
}

// ============================================================================
// Built-in Synthetic Stage 1 + Stage 2 (--mode=all) Closed-Loop Self-Test
// ============================================================================

void precompute_undistorted_rays(
  const cv::Size & img_size, double fx, double fy, double cx, double cy,
  const std::array<double, 5> & d, std::vector<float> & xu_grid, std::vector<float> & yu_grid)
{
  const int W = img_size.width;
  const int H = img_size.height;
  xu_grid.resize(static_cast<size_t>(W * H));
  yu_grid.resize(static_cast<size_t>(W * H));

  const double k1 = d[0], k2 = d[1], p1 = d[2], p2 = d[3], k3 = d[4];
  for (int v = 0; v < H; ++v) {
    const double yd = (v - cy) / fy;
    for (int u = 0; u < W; ++u) {
      const double xd = (u - cx) / fx;
      double x = xd;
      double y = yd;
      for (int it = 0; it < 5; ++it) {
        const double r2 = x * x + y * y;
        const double r4 = r2 * r2;
        const double r6 = r4 * r2;
        const double cr = 1.0 + k1 * r2 + k2 * r4 + k3 * r6;
        const double dx_tang = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        const double dy_tang = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        x = (xd - dx_tang) / cr;
        y = (yd - dy_tang) / cr;
      }
      const size_t idx = static_cast<size_t>(v) * static_cast<size_t>(W) + static_cast<size_t>(u);
      xu_grid[idx] = static_cast<float>(x);
      yu_grid[idx] = static_cast<float>(y);
    }
  }
}

cv::Mat render_synthetic_chessboard(
  const cv::Size & img_size, const cv::Size & pattern_size, double square_mm,
  const cv::Mat & K_gt, const cv::Mat & D_gt,
  const std::vector<float> & xu_grid, const std::vector<float> & yu_grid,
  const cv::Vec3d & rvec, const cv::Vec3d & tvec)
{
  cv::Mat img(img_size, CV_8UC1, cv::Scalar(128));

  cv::Mat R;
  cv::Rodrigues(rvec, R);
  cv::Mat M = (cv::Mat_<double>(3, 3) <<
    R.at<double>(0, 0), R.at<double>(0, 1), tvec[0],
    R.at<double>(1, 0), R.at<double>(1, 1), tvec[1],
    R.at<double>(2, 0), R.at<double>(2, 1), tvec[2]);
  cv::Mat H_inv = M.inv();

  const double x_min_b = -2.2 * square_mm;
  const double x_max_b = (pattern_size.width + 1.2) * square_mm;
  const double y_min_b = -2.2 * square_mm;
  const double y_max_b = (pattern_size.height + 1.2) * square_mm;

  const std::vector<cv::Point3f> outer_3d = {
    {static_cast<float>(x_min_b), static_cast<float>(y_min_b), 0.0f},
    {static_cast<float>(x_max_b), static_cast<float>(y_min_b), 0.0f},
    {static_cast<float>(x_max_b), static_cast<float>(y_max_b), 0.0f},
    {static_cast<float>(x_min_b), static_cast<float>(y_max_b), 0.0f},
  };
  std::vector<cv::Point2f> outer_2d;
  cv::projectPoints(outer_3d, rvec, tvec, K_gt, D_gt, outer_2d);

  float min_u = static_cast<float>(img_size.width), max_u = 0.0f;
  float min_v = static_cast<float>(img_size.height), max_v = 0.0f;
  for (const auto & p : outer_2d) {
    min_u = std::min(min_u, p.x);
    max_u = std::max(max_u, p.x);
    min_v = std::min(min_v, p.y);
    max_v = std::max(max_v, p.y);
  }

  const int u0 = std::clamp(static_cast<int>(std::floor(min_u)) - 25, 0, img_size.width - 1);
  const int u1 = std::clamp(static_cast<int>(std::ceil(max_u)) + 25, 0, img_size.width - 1);
  const int v0 = std::clamp(static_cast<int>(std::floor(min_v)) - 25, 0, img_size.height - 1);
  const int v1 = std::clamp(static_cast<int>(std::ceil(max_v)) + 25, 0, img_size.height - 1);

  const double h00 = H_inv.at<double>(0, 0), h01 = H_inv.at<double>(0, 1), h02 = H_inv.at<double>(0, 2);
  const double h10 = H_inv.at<double>(1, 0), h11 = H_inv.at<double>(1, 1), h12 = H_inv.at<double>(1, 2);
  const double h20 = H_inv.at<double>(2, 0), h21 = H_inv.at<double>(2, 1), h22 = H_inv.at<double>(2, 2);

  const double sq_x_min = -square_mm;
  const double sq_x_max = pattern_size.width * square_mm;
  const double sq_y_min = -square_mm;
  const double sq_y_max = pattern_size.height * square_mm;
  const double inv_s = 1.0 / square_mm;

  const double offsets[2] = {-0.25, 0.25};
  const double fx = K_gt.at<double>(0, 0);
  const double fy = K_gt.at<double>(1, 1);

  for (int v = v0; v <= v1; ++v) {
    uint8_t * row_ptr = img.ptr<uint8_t>(v);
    const size_t base_idx = static_cast<size_t>(v) * static_cast<size_t>(img_size.width);
    for (int u = u0; u <= u1; ++u) {
      const float xu_c = xu_grid[base_idx + static_cast<size_t>(u)];
      const float yu_c = yu_grid[base_idx + static_cast<size_t>(u)];

      double accum = 0.0;
      for (double dv : offsets) {
        for (double du : offsets) {
          const double xu = xu_c + du / fx;
          const double yu = yu_c + dv / fy;
          const double wz = h20 * xu + h21 * yu + h22;
          if (wz <= 1e-6) {
            accum += 128.0;
            continue;
          }
          const double xb = (h00 * xu + h01 * yu + h02) / wz;
          const double yb = (h10 * xu + h11 * yu + h12) / wz;
          if (xb < x_min_b || xb > x_max_b || yb < y_min_b || yb > y_max_b) {
            accum += 128.0;
          } else if (xb < sq_x_min || xb > sq_x_max || yb < sq_y_min || yb > sq_y_max) {
            accum += 242.0;
          } else {
            const int ix = static_cast<int>(std::floor((xb - sq_x_min) * inv_s));
            const int iy = static_cast<int>(std::floor((yb - sq_y_min) * inv_s));
            accum += ((ix + iy) & 1) ? 242.0 : 18.0;
          }
        }
      }
      row_ptr[u] = static_cast<uint8_t>(std::clamp(std::round(accum * 0.25), 0.0, 255.0));
    }
  }
  return img;
}

int run_self_test()
{
  const cv::Size img_size(1440, 1080);
  // Use an EVEN x EVEN inner-corner board (10x8 -> 11x9 squares) so 180-deg rotational symmetry
  // is genuinely present and our 180-deg canonicalizer is rigorously exercised end-to-end!
  const cv::Size pattern_size(10, 8);
  const double square_mm = 25.0;

  const double fx_gt = 1765.0, fy_gt = 1768.0, cx_gt = 712.0, cy_gt = 546.0;
  const std::array<double, 5> d_gt = {-0.072, 0.105, 0.0004, -0.0021, 0.0};
  const cv::Mat K_gt = (cv::Mat_<double>(3, 3) << fx_gt, 0, cx_gt, 0, fy_gt, cy_gt, 0, 0, 1);
  const cv::Mat D_gt = (cv::Mat_<double>(1, 5) << d_gt[0], d_gt[1], d_gt[2], d_gt[3], d_gt[4]);

  // 1. Unit-test Stage 1 & Stage 2 StabilityTrackers, 180-deg canonicalizer, and wrap-safe span
  {
    StabilityTracker intr_tracker;
    std::vector<cv::Point2f> pts(static_cast<size_t>(pattern_size.area()), cv::Point2f(100.0f, 100.0f));
    std::vector<cv::Point2f> jmp(static_cast<size_t>(pattern_size.area()), cv::Point2f(104.0f, 100.0f));
    if (intr_tracker.update(true, pts).stable) throw std::runtime_error("Self-test: intr stable @1");
    if (intr_tracker.update(true, jmp).stable) throw std::runtime_error("Self-test: intr jump reset");
    for (int f = 0; f < 2; ++f) {
      for (auto & p : jmp) p.x += 0.3f;
      if (intr_tracker.update(true, jmp).stable) throw std::runtime_error("Self-test: intr early stable");
    }
    if (!intr_tracker.update(true, jmp).stable) {
      throw std::runtime_error("Self-test: intr expected stable @4");
    }

    HandEyeStabilityTracker he_tracker;
    const Eigen::Quaterniond q0 = Eigen::Quaterniond::Identity();
    const Eigen::Quaterniond q_jump(Eigen::AngleAxisd(0.45 * kDegToRad, Eigen::Vector3d::UnitZ()));
    const Eigen::Quaterniond q_tiny(Eigen::AngleAxisd(0.05 * kDegToRad, Eigen::Vector3d::UnitY()));
    he_tracker.update(true, pts, q0);
    he_tracker.update(true, pts, q0);
    he_tracker.update(true, pts, q0);
    // 4th frame has steady corners (0 px) but 0.45 deg (> 0.15 deg) IMU jump -> must NOT be stable!
    if (he_tracker.update(true, pts, q_jump).stable) {
      throw std::runtime_error("Self-test: HandEyeStabilityTracker failed to reject IMU motion");
    }
    he_tracker.update(true, pts, q_jump);
    he_tracker.update(true, pts, q_jump * q_tiny);
    if (!he_tracker.update(true, pts, q_jump * q_tiny).stable) {
      throw std::runtime_error("Self-test: HandEyeStabilityTracker expected stable on 4th steady frame");
    }

    // Verify 180-deg rigid corner canonicalizer recovers exact ordering after std::reverse
    std::vector<cv::Point2f> grid_orig;
    for (int i = 0; i < pattern_size.height; ++i) {
      for (int j = 0; j < pattern_size.width; ++j) {
        grid_orig.emplace_back(400.0f + j * 25.0f, 300.0f + i * 25.0f);
      }
    }
    std::vector<cv::Point2f> grid_rev = grid_orig;
    std::reverse(grid_rev.begin(), grid_rev.end());
    canonicalize_handeye_corners(grid_rev, pattern_size, 5.0);
    if (mean_corner_displacement_px(grid_orig, grid_rev, false) > 1e-5) {
      throw std::runtime_error("Self-test: 180-deg canonicalizer failed to restore ordering");
    }

    // Verify circular wrap-around yaw span across +-180 deg seam
    const double wrap_span = circular_angle_span_deg({176.0, 179.0, -176.0, -173.0});
    if (std::abs(wrap_span - 11.0) > 1e-6) {
      throw std::runtime_error("Self-test: circular_angle_span_deg failed across +-180 seam");
    }

    // Verify CLI enforces explicit square_mm in --mode=all & --mode=handeye, while optional in --no-gimbal
    {
      char p0[] = "auto_calibrate_camera";
      char p1[] = "configs/standard3.yaml";
      char p2[] = "11x8";
      char p3[] = "25";
      char p_nogim[] = "--no-gimbal";
      char * argv_missing_sq[] = {p0, p1, p2};
      Options o1;
      if (parse_cli(3, argv_missing_sq, o1)) {
        throw std::runtime_error("Self-test: parse_cli should reject missing square_mm in --mode=all");
      }
      char * argv_with_sq[] = {p0, p1, p2, p3};
      Options o2;
      if (!parse_cli(4, argv_with_sq, o2) || o2.mode != CalibMode::All ||
          std::abs(o2.square_mm - 25.0) > 1e-9) {
        throw std::runtime_error("Self-test: parse_cli failed on <cfg> 11x8 25");
      }
      char * argv_intr_only[] = {p0, p1, p2, p_nogim};
      Options o3;
      if (!parse_cli(4, argv_intr_only, o3) || o3.mode != CalibMode::Intrinsics ||
          std::abs(o3.square_mm - 20.0) > 1e-9) {
        throw std::runtime_error("Self-test: parse_cli failed on --no-gimbal optional square_mm");
      }
    }
  }

  // 2. Precompute distortion ray lookup once for 1440x1080
  std::vector<float> xu_grid, yu_grid;
  precompute_undistorted_rays(img_size, fx_gt, fy_gt, cx_gt, cy_gt, d_gt, xu_grid, yu_grid);

  const fs::path tmp_dir =
    fs::temp_directory_path() / fmt::format("sp_auto_calib_selftest_{}", ::getpid());
  const fs::path intr_imgs_dir = tmp_dir / "intrinsics_imgs";
  const fs::path he_imgs_dir = tmp_dir / "handeye_imgs";
  const fs::path tmp_yaml = tmp_dir / "standard3_copy.yaml";

  struct DirCleanup
  {
    fs::path p;
    ~DirCleanup()
    {
      std::error_code ec;
      fs::remove_all(p, ec);
    }
  } cleanup{tmp_dir};

  fs::create_directories(intr_imgs_dir);
  fs::create_directories(he_imgs_dir);

  const fs::path src_template("configs/standard3.yaml");
  if (!fs::is_regular_file(src_template)) {
    throw std::runtime_error("Self-test requires configs/standard3.yaml in working directory");
  }
  fs::copy_file(src_template, tmp_yaml, fs::copy_options::overwrite_existing);

  // Inject a non-trivial orthogonal R_gimbal2imubody (90-deg Z rotation: [[0,-1,0],[1,0,0],[0,0,1]])
  // into tmp_yaml while keeping comments intact, to verify R_gimbal2imubody handling end-to-end!
  const Eigen::Matrix3d R_gimbal2imubody_gt =
    (Eigen::Matrix3d() << 0.0, -1.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0).finished();
  {
    std::ifstream in(tmp_yaml);
    std::string yaml_txt((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    in.close();
    const std::regex re_g2i(R"(R_gimbal2imubody\s*:\s*\[[^\]]*\])");
    yaml_txt = std::regex_replace(
      yaml_txt, re_g2i, "R_gimbal2imubody: [0, -1, 0, 1, 0, 0, 0, 0, 1]");
    std::ofstream out(tmp_yaml, std::ios::trunc);
    out << yaml_txt;
  }

  // 3. Render 15 diverse Stage 1 intrinsics views (+ 1 duplicate to test Stage 1 deduplication)
  struct PoseSpec
  {
    double rx_deg, ry_deg, rz_deg;
    double tx, ty, tz;
  };
  const std::array<PoseSpec, 15> intr_poses = {{
    {  0.0,   0.0,   2.0, -112.0,  -88.0,  920.0},
    { 24.0,   8.0,  -6.0, -275.0, -205.0,  980.0},
    {-23.0,  10.0,   5.0,   65.0, -195.0, 1000.0},
    { 18.0, -25.0,  11.0, -265.0,   35.0, 1020.0},
    {-20.0,  26.0, -12.0,   75.0,   40.0, 1040.0},
    { 28.0,  20.0,  18.0, -118.0, -190.0,  860.0},
    {-27.0, -22.0, -16.0, -110.0,   25.0,  880.0},
    { 12.0,  29.0,  -8.0, -295.0,  -85.0, 1080.0},
    {-14.0, -28.0,   9.0,   90.0,  -90.0, 1100.0},
    { 26.0, -15.0,  24.0, -180.0, -145.0,  790.0},
    {-25.0,  16.0, -22.0,  -35.0,  -30.0,  810.0},
    { 30.0,   4.0,  -3.0, -120.0,  -70.0, 1180.0},
    { -5.0,  31.0,  14.0, -145.0, -105.0, 1160.0},
    { 21.0,  22.0, -28.0,   30.0, -155.0,  950.0},
    {-22.0, -21.0,  27.0, -235.0,   10.0,  960.0},
  }};

  for (size_t i = 0; i < intr_poses.size(); ++i) {
    const auto & ps = intr_poses[i];
    const cv::Vec3d rvec(ps.rx_deg * kDegToRad, ps.ry_deg * kDegToRad, ps.rz_deg * kDegToRad);
    const cv::Vec3d tvec(ps.tx, ps.ty, ps.tz);
    cv::Mat synth = render_synthetic_chessboard(
      img_size, pattern_size, square_mm, K_gt, D_gt, xu_grid, yu_grid, rvec, tvec);
    if (!cv::imwrite((intr_imgs_dir / fmt::format("pose_{:02d}.png", i)).string(), synth)) {
      throw std::runtime_error("Self-test failed writing Stage 1 synthetic image");
    }
    if (i == 0) {
      cv::imwrite((intr_imgs_dir / "pose_00_dup.png").string(), synth);
    }
  }

  // 4. Define Ground-Truth Hand-Eye Extrinsics & Fixed World Chessboard Pose for Stage 2
  const Eigen::Matrix3d R_gimbal2ideal{{0, -1, 0}, {0, 0, -1}, {1, 0, 0}};
  const Eigen::Vector3d cam_ypr_gt_deg(1.50, -7.20, 0.90);
  const Eigen::Matrix3d R_camera2ideal_gt =
    Eigen::AngleAxisd(cam_ypr_gt_deg[0] * kDegToRad, Eigen::Vector3d::UnitY()).toRotationMatrix() *
    Eigen::AngleAxisd(cam_ypr_gt_deg[1] * kDegToRad, Eigen::Vector3d::UnitX()).toRotationMatrix() *
    Eigen::AngleAxisd(cam_ypr_gt_deg[2] * kDegToRad, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  const Eigen::Matrix3d R_camera2gimbal_gt = R_gimbal2ideal.transpose() * R_camera2ideal_gt;
  const Eigen::Vector3d t_camera2gimbal_gt_m(0.132, 0.104, 0.025);
  const Eigen::Vector3d t_camera2gimbal_gt_mm = t_camera2gimbal_gt_m * 1e3;

  const Eigen::Matrix3d R_gimbal2camera_gt = R_camera2gimbal_gt.transpose();
  const Eigen::Vector3d t_gimbal2camera_gt_mm = -R_gimbal2camera_gt * t_camera2gimbal_gt_mm;

  const Eigen::Vector3d board_ypr_gt_deg(6.50, 11.20, -0.80);
  const Eigen::Matrix3d R_board2world_gt = tools::rotation_matrix(board_ypr_gt_deg * kDegToRad);
  // Place fixed board at D ~ 1.35 m ahead in world frame, aligned near neutral camera pitch (-7.2 deg)
  const Eigen::Vector3d t_board2world_gt_m(1.35, 0.08, -0.14);
  const Eigen::Vector3d t_board2world_gt_mm = t_board2world_gt_m * 1e3;

  const Eigen::Matrix3d R_std_from_board =
    (Eigen::Matrix3d() << 0.0, -1.0, 0.0, 0.0, 0.0, -1.0, 1.0, 0.0, 0.0).finished();
  const Eigen::Vector3d center_offset_mm(
    0.5 * (pattern_size.width - 1) * square_mm,
    0.5 * (pattern_size.height - 1) * square_mm,
    0.0);

  // 15 gimbal poses (5 Yaw x 3 Pitch grid around neutral, dYaw = 20 deg >= 8 deg, dPitch = 13 deg >= 5 deg)
  const std::array<double, 5> yaw_grid_deg = {-10.0, -5.0, 0.0, 5.0, 10.0};
  const std::array<double, 3> pitch_grid_deg = {-6.5, 0.0, 6.5};
  const std::array<double, 3> roll_pert_deg = {-2.0, 0.5, 2.0};

  int he_idx = 0;
  for (size_t ip = 0; ip < pitch_grid_deg.size(); ++ip) {
    for (size_t iy = 0; iy < yaw_grid_deg.size(); ++iy) {
      ++he_idx;
      const Eigen::Vector3d gimbal_ypr_rad(
        yaw_grid_deg[iy] * kDegToRad,
        pitch_grid_deg[ip] * kDegToRad,
        roll_pert_deg[(iy + ip) % 3] * kDegToRad);
      const Eigen::Matrix3d R_gimbal2world = tools::rotation_matrix(gimbal_ypr_rad);
      const Eigen::Matrix3d R_world2gimbal = R_gimbal2world.transpose();

      // Convert gimbal pose into IMU quaternion via R_imubody2imuabs = R_g2i * R_g2w * R_g2i^T
      const Eigen::Matrix3d R_imubody2imuabs =
        R_gimbal2imubody_gt * R_gimbal2world * R_gimbal2imubody_gt.transpose();
      const Eigen::Quaterniond q_imu = Eigen::Quaterniond(R_imubody2imuabs).normalized();

      // Compute board-to-camera transform in uncentered rasterizer coordinates P_unc
      const Eigen::Matrix3d R_cam_from_std =
        R_gimbal2camera_gt * R_world2gimbal * R_board2world_gt * R_std_from_board.transpose();
      const Eigen::Vector3d t_cam_from_std =
        R_gimbal2camera_gt * R_world2gimbal * t_board2world_gt_mm + t_gimbal2camera_gt_mm;
      const Eigen::Vector3d t_cam_from_unc = t_cam_from_std - R_cam_from_std * center_offset_mm;

      cv::Mat R_cv;
      cv::eigen2cv(R_cam_from_std, R_cv);
      cv::Vec3d rvec_cv;
      cv::Rodrigues(R_cv, rvec_cv);
      const cv::Vec3d tvec_cv(t_cam_from_unc.x(), t_cam_from_unc.y(), t_cam_from_unc.z());

      cv::Mat synth = render_synthetic_chessboard(
        img_size, pattern_size, square_mm, K_gt, D_gt, xu_grid, yu_grid, rvec_cv, tvec_cv);

      const fs::path img_p = he_imgs_dir / fmt::format("{:02d}.png", he_idx);
      const fs::path txt_p = he_imgs_dir / fmt::format("{:02d}.txt", he_idx);
      if (!cv::imwrite(img_p.string(), synth)) {
        throw std::runtime_error("Self-test failed writing Stage 2 synthetic image");
      }
      write_quaternion_wxyz_file(txt_p, q_imu);

      // Write a near-duplicate gimbal pose (< 0.5 deg) after #01 to verify Stage 2 deduplication
      if (he_idx == 1) {
        cv::imwrite((he_imgs_dir / "01_dup.png").string(), synth);
        write_quaternion_wxyz_file(he_imgs_dir / "01_dup.txt", q_imu);
      }
    }
  }

  // 5. Execute full --mode=all closed-loop pipeline on tmp_yaml
  Options test_opts;
  test_opts.config_path = tmp_yaml.string();
  test_opts.mode = CalibMode::All;
  test_opts.cols = pattern_size.width;
  test_opts.rows = pattern_size.height;
  test_opts.square_mm = square_mm;
  test_opts.square_mm_set = true;
  test_opts.samples = 15;
  test_opts.min_samples = 12;
  test_opts.max_error_px = 0.25;
  test_opts.handeye_samples = 15;
  test_opts.min_handeye_samples = 12;
  test_opts.min_gimbal_step_deg = 3.5;
  test_opts.min_yaw_span_deg = 8.0;
  test_opts.min_pitch_span_deg = 5.0;
  test_opts.max_board_pos_rms_m = 0.05;
  test_opts.headless = true;
  test_opts.images_dir = intr_imgs_dir.string();
  test_opts.handeye_images_dir = he_imgs_dir.string();

  const int rc = run_offline_mode(test_opts);
  if (rc != 0) {
    throw std::runtime_error("Self-test run_offline_mode(--mode=all) returned non-zero");
  }

  // 6. Strict Accuracy & YAML Comment/Field Preservation Assertions
  const YAML::Node updated = YAML::LoadFile(tmp_yaml.string());
  const auto cm = updated["camera_matrix"].as<std::vector<double>>();
  const auto dc = updated["distort_coeffs"].as<std::vector<double>>();
  const auto rc2g = updated["R_camera2gimbal"].as<std::vector<double>>();
  const auto tc2g = updated["t_camera2gimbal"].as<std::vector<double>>();
  if (cm.size() != 9 || dc.size() != 5 || rc2g.size() != 9 || tc2g.size() != 3) {
    throw std::runtime_error("Self-test YAML array size mismatch");
  }

  const double rel_fx = std::abs(cm[0] - fx_gt) / fx_gt;
  const double rel_fy = std::abs(cm[4] - fy_gt) / fy_gt;
  const double rel_cx = std::abs(cm[2] - cx_gt) / cx_gt;
  const double rel_cy = std::abs(cm[5] - cy_gt) / cy_gt;
  if (rel_fx >= 0.01 || rel_fy >= 0.01 || rel_cx >= 0.01 || rel_cy >= 0.01) {
    throw std::runtime_error(fmt::format(
      "Self-test intrinsic accuracy exceeded 1.0% limit: fx={:.4f}%, fy={:.4f}%, cx={:.4f}%, cy={:.4f}%",
      rel_fx * 100.0, rel_fy * 100.0, rel_cx * 100.0, rel_cy * 100.0));
  }

  const Eigen::Matrix3d R_c2g_est =
    Eigen::Matrix<double, 3, 3, Eigen::RowMajor>(rc2g.data());
  const Eigen::Vector3d t_c2g_est(tc2g[0], tc2g[1], tc2g[2]);
  const double rot_err_deg = rotation_angle_deg(R_camera2gimbal_gt, R_c2g_est);
  const double trans_err_mm = (t_c2g_est - t_camera2gimbal_gt_m).norm() * 1e3;

  if (rot_err_deg >= 0.15) {
    throw std::runtime_error(fmt::format(
      "Self-test hand-eye rotation error {:.4f} deg exceeded 0.15 deg limit", rot_err_deg));
  }
  if (trans_err_mm >= 5.0) {
    throw std::runtime_error(fmt::format(
      "Self-test hand-eye translation error {:.3f} mm exceeded 5.0 mm limit", trans_err_mm));
  }

  if (updated["enemy_color"].as<std::string>() != "red" ||
      updated["R_gimbal2imubody"].as<std::vector<double>>().size() != 9 ||
      !updated["serial_imu"] || !updated["fire_thresh"]) {
    throw std::runtime_error("Self-test YAML lost existing unrelated parameters");
  }

  std::ifstream raw_in(tmp_yaml);
  const std::string updated_text(
    (std::istreambuf_iterator<char>(raw_in)), std::istreambuf_iterator<char>());
  for (const char * marker : {
         "#####-----神经网络参数-----#####",
         "# 重投影误差:",
         "# 相机同理想情况的偏角:",
         "# 标定板到世界坐标系原点的水平距离:",
         "# 标定板同竖直摆放时的偏角:",
         "serial_imu:",
       }) {
    if (updated_text.find(marker) == std::string::npos) {
      throw std::runtime_error(std::string("Self-test YAML lost comment/section: ") + marker);
    }
  }

  tools::logger()->info(
    "[auto_calibrate self-test] PASS (--mode=all, 10x8 even-symmetric board, non-identity R_gimbal2imubody) | "
    "Intrinsics rel_err(fx={:.3f}%, fy={:.3f}%, cx={:.3f}%, cy={:.3f}%) | "
    "Hand-Eye R_err={:.4f} deg (<0.15 deg), t_err={:.3f} mm (<5.0 mm) | "
    "All 4 diagnostic comments & original YAML fields 100% preserved.",
    rel_fx * 100.0, rel_fy * 100.0, rel_cx * 100.0, rel_cy * 100.0, rot_err_deg, trans_err_mm);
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
  if (!opts.images_dir.empty()) {
    return run_offline_mode(opts);
  }
  return run_live_mode(opts);
}
catch (const std::exception & e)
{
  tools::logger()->error("[auto_calibrate_camera] {}", e.what());
  return 1;
}
