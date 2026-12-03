#include <yaml-cpp/yaml.h>

#include <chrono>
#include <opencv2/opencv.hpp>
#include <optional>
#include <thread>

#include "io/camera.hpp"
#include "io/gimbal/gimbal.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_buff/buff_aimer.hpp"
#include "tasks/auto_buff/buff_detector.hpp"
#include "tasks/auto_buff/buff_solver.hpp"
#include "tasks/auto_buff/buff_target.hpp"
#include "tasks/auto_buff/buff_type.hpp"
#include "tools/exiter.hpp"
#include "tools/img_tools.hpp"
#include "tools/logger.hpp"
#include "tools/math_tools.hpp"
#include "tools/plotter.hpp"
#include "tools/recorder.hpp"

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path   | | yaml配置文件路径 }";

using namespace std::chrono_literals;

int main(int argc, char * argv[]) try
{
  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>("@config-path");
  if (cli.has("help") || !cli.has("@config-path")) {
    cli.printMessage();
    return 0;
  }

  tools::Exiter exiter;
  tools::Plotter plotter;

  auto yaml = YAML::LoadFile(config_path);
  const bool enable_recorder = yaml["enable_recorder"].as<bool>(false);
  const bool async_infer = yaml["async_infer"].as<bool>(true);
  std::optional<tools::Recorder> recorder;
  if (enable_recorder) recorder.emplace();

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  auto_aim::YOLO yolo(config_path, yaml["yolo_debug"].as<bool>(false));
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  auto_buff::Buff_Detector buff_detector(config_path);
  auto_buff::Solver buff_solver(config_path);
  auto_buff::SmallTarget buff_small_target;
  auto_buff::BigTarget buff_big_target;
  auto_buff::Aimer buff_aimer(config_path);

  std::atomic<bool> quit = false;

  std::atomic<io::GimbalMode> mode{io::GimbalMode::IDLE};
  auto last_mode{io::GimbalMode::IDLE};

  auto plan_thread = std::thread([&]() {
    auto next_tick = std::chrono::steady_clock::now();

    while (!quit) {
      next_tick += 10ms;
      if (!target_queue.empty() && mode == io::GimbalMode::AUTO_AIM) {
        auto target = target_queue.front();
        auto gs = gimbal.state();
        auto plan = planner.plan(std::move(target), gs.bullet_speed);

        gimbal.send(
          plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
          plan.pitch_acc);
      }
      const auto now = std::chrono::steady_clock::now();
      if (next_tick > now) {
        std::this_thread::sleep_until(next_tick);
      } else {
        next_tick = now;
      }
    }
  });

  try {
  while (!exiter.exit()) {
    mode = gimbal.mode();

    if (last_mode != mode) {
      tools::logger()->info("Switch to {}", gimbal.str(mode));
      last_mode = mode.load();
    }

    cv::Mat img;
    std::chrono::steady_clock::time_point t;
    camera.read(img, t);

    const auto cur_mode = mode.load();

    /// 自瞄
    if (cur_mode == io::GimbalMode::AUTO_AIM) {
      if (async_infer) {
        if (!yolo.submit_async(img, t)) continue;
        if (yolo.async_pending() < 2) continue;
        auto res = yolo.pop_async();
        if (!res.has_value()) continue;

        auto q = gimbal.q(res->timestamp);
        if (recorder) recorder->record(res->img, q, res->timestamp);
        solver.set_R_gimbal2world(q);
        target_queue.push(tracker.track(res->armors, res->timestamp));
      } else {
        auto q = gimbal.q(t);
        if (recorder) recorder->record(img, q, t);
        solver.set_R_gimbal2world(q);
        auto armors = yolo.detect(img);
        target_queue.push(tracker.track(armors, t));
      }
    }

    /// 打符
    else if (cur_mode == io::GimbalMode::SMALL_BUFF || cur_mode == io::GimbalMode::BIG_BUFF) {
      yolo.reset_async();
      auto q = gimbal.q(t);
      auto gs = gimbal.state();
      if (recorder) recorder->record(img, q, t);
      buff_solver.set_R_gimbal2world(q);

      auto power_runes = buff_detector.detect(img);

      buff_solver.solve(power_runes);

      auto_aim::Plan buff_plan;
      if (cur_mode == io::GimbalMode::SMALL_BUFF) {
        buff_small_target.get_target(power_runes, t);
        auto target_copy = buff_small_target;
        buff_plan = buff_aimer.mpc_aim(target_copy, t, gs, true);
      } else if (cur_mode == io::GimbalMode::BIG_BUFF) {
        buff_big_target.get_target(power_runes, t);
        auto target_copy = buff_big_target;
        buff_plan = buff_aimer.mpc_aim(target_copy, t, gs, true);
      }
      gimbal.send(
        buff_plan.control, buff_plan.fire, buff_plan.yaw, buff_plan.yaw_vel, buff_plan.yaw_acc,
        buff_plan.pitch, buff_plan.pitch_vel, buff_plan.pitch_acc);

    } else {
      yolo.reset_async();
      if (recorder) recorder->record(img, gimbal.q(t), t);
      gimbal.send(false, false, 0, 0, 0, 0, 0, 0);
    }
  }

  }
  catch (...) {
    quit = true;
    if (plan_thread.joinable()) plan_thread.join();
    throw;
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return 0;
}
catch (const std::exception & e)
{
  tools::logger()->error("[standard_mpc] {}", e.what());
  return 1;
}
