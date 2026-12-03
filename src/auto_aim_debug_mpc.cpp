#include <fmt/core.h>
#include <yaml-cpp/yaml.h>

#include <atomic>
#include <chrono>
#include <mutex>
#include <nlohmann/json.hpp>
#include <opencv2/opencv.hpp>
#include <thread>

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
#include "tools/plotter.hpp"
#include "tools/thread_safe_queue.hpp"

using namespace std::chrono_literals;

const std::string keys =
  "{help h usage ? |                        | 输出命令行参数说明}"
  "{@config-path   | configs/standard3.yaml | 位置参数，yaml配置文件路径 }";

int main(int argc, char * argv[]) try
{
  tools::Exiter exiter;
  tools::Plotter plotter;

  cv::CommandLineParser cli(argc, argv, keys);
  auto config_path = cli.get<std::string>(0);
  if (cli.has("help") || config_path.empty()) {
    cli.printMessage();
    return 0;
  }

  auto yaml = YAML::LoadFile(config_path);
  const bool async_infer = yaml["async_infer"].as<bool>(true);

  io::Gimbal gimbal(config_path);
  io::Camera camera(config_path);

  auto_aim::YOLO yolo(config_path, true);
  auto_aim::Solver solver(config_path);
  auto_aim::Tracker tracker(config_path, solver);
  auto_aim::Planner planner(config_path);

  tools::ThreadSafeQueue<std::optional<auto_aim::Target>, true> target_queue(1);
  target_queue.push(std::nullopt);

  std::atomic<bool> quit = false, failed = false;
  std::mutex planner_mutex;
  auto plan_thread = std::thread([&]() {
    auto t0 = std::chrono::steady_clock::now();
    uint16_t last_bullet_count = 0;

    try {
      while (!quit) {
        auto target = target_queue.front();
        auto gs = gimbal.state();
        auto plan = [&] {
          std::lock_guard<std::mutex> lock(planner_mutex);
          return planner.plan(target, gs.bullet_speed);
        }();

        gimbal.send(
          plan.control, plan.fire, plan.yaw, plan.yaw_vel, plan.yaw_acc, plan.pitch, plan.pitch_vel,
          plan.pitch_acc);

        auto fired = gs.bullet_count > last_bullet_count;
        last_bullet_count = gs.bullet_count;

        nlohmann::json data;
        data["t"] = tools::delta_time(std::chrono::steady_clock::now(), t0);

        data["gimbal_yaw"] = gs.yaw;
        data["gimbal_yaw_vel"] = gs.yaw_vel;
        data["gimbal_pitch"] = gs.pitch;
        data["gimbal_pitch_vel"] = gs.pitch_vel;

        data["target_yaw"] = plan.target_yaw;
        data["target_pitch"] = plan.target_pitch;

        data["plan_yaw"] = plan.yaw;
        data["plan_yaw_vel"] = plan.yaw_vel;
        data["plan_yaw_acc"] = plan.yaw_acc;

        data["plan_pitch"] = plan.pitch;
        data["plan_pitch_vel"] = plan.pitch_vel;
        data["plan_pitch_acc"] = plan.pitch_acc;

        data["fire"] = plan.fire ? 1 : 0;
        data["fired"] = fired ? 1 : 0;

        if (target.has_value()) {
          const auto & x = target->ekf_x();
          data["target_z"] = x[4];
          data["target_vz"] = x[5];
          data["w"] = x[7];
        } else {
          data["w"] = 0.0;
        }

        plotter.plot(data);

        std::this_thread::sleep_for(10ms);
      }
    } catch (const std::exception & error) {
      tools::logger()->error("[auto_aim_debug_mpc planner] {}", error.what());
      failed = true;
      quit = true;
    }
  });

  auto process_frame =
    [&](cv::Mat & frame_img, std::vector<auto_aim::Armor> & armors,
        std::chrono::steady_clock::time_point frame_t) -> bool {
    auto q = gimbal.q(frame_t);
    solver.set_R_gimbal2world(q);
    auto target = tracker.track(armors, frame_t);
    target_queue.push(target);

    if (target) {
      // 当前帧target更新后
      std::vector<Eigen::Vector4d> armor_xyza_list = target->armor_xyza_list();
      for (const Eigen::Vector4d & xyza : armor_xyza_list) {
        auto image_points =
          solver.reproject_armor(xyza.head(3), xyza[3], target->armor_type, target->name);
        tools::draw_points(frame_img, image_points, {0, 255, 0});
      }

      Eigen::Vector4d aim_xyza;
      {
        std::lock_guard<std::mutex> lock(planner_mutex);
        aim_xyza = planner.debug_xyza;
      }
      auto image_points =
        solver.reproject_armor(aim_xyza.head(3), aim_xyza[3], target->armor_type, target->name);
      tools::draw_points(frame_img, image_points, {0, 0, 255});
    }

    cv::resize(frame_img, frame_img, {}, 0.5, 0.5);  // 显示时缩小图片尺寸
    cv::imshow("reprojection", frame_img);
    auto key = cv::waitKey(1);
    return key != 'q';
  };

  try {
    while (!quit && !exiter.exit()) {
      cv::Mat img;
      std::chrono::steady_clock::time_point t;
      camera.read(img, t);

      if (async_infer) {
        if (!yolo.submit_async(img, t)) continue;
        if (yolo.async_pending() < 2) continue;
        auto res = yolo.pop_async();
        if (res && !process_frame(res->img, res->armors, res->timestamp)) break;
      } else {
        auto armors = yolo.detect(img);
        if (!process_frame(img, armors, t)) break;
      }
    }

  } catch (...) {
    quit = true;
    if (plan_thread.joinable()) plan_thread.join();
    try { gimbal.send(false, false, 0, 0, 0, 0, 0, 0); } catch (...) {}
    throw;
  }

  quit = true;
  if (plan_thread.joinable()) plan_thread.join();
  gimbal.send(false, false, 0, 0, 0, 0, 0, 0);

  return failed ? 1 : 0;
}
catch (const std::exception & error)
{
  tools::logger()->error("[auto_aim_debug_mpc] {}", error.what());
  return 1;
}
