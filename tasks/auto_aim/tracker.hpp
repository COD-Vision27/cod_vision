#ifndef AUTO_AIM__TRACKER_HPP
#define AUTO_AIM__TRACKER_HPP

#include <chrono>
#include <optional>
#include <string>
#include <vector>

#include "solver.hpp"
#include "target.hpp"

namespace auto_aim
{
class Tracker
{
public:
  Tracker(const std::string & config_path, Solver & solver);

  std::string state() const;
  void set_enemy_color(Color c) { enemy_color_ = c; }
  Color enemy_color() const { return enemy_color_; }

  // Filters detections by color and solves the observations consumed by the filter.
  // Returns an owned snapshot so the planner can run independently of the tracker.
  std::optional<Target> track(
    std::vector<Armor> & armors, std::chrono::steady_clock::time_point t);

private:
  enum class State { lost, detecting, tracking, temp_lost };

  Solver & solver_;
  Color enemy_color_;
  double max_dt_;
  double acceleration_variance_, angular_acceleration_variance_;
  double initial_radius_variance_, initial_dr_variance_, initial_dz_variance_;
  int min_detect_count_;
  int max_temp_lost_count_;
  int outpost_max_temp_lost_count_;
  int detect_count_ = 0;
  int temp_lost_count_ = 0;
  State state_ = State::lost;
  std::optional<Target> target_;
  std::chrono::steady_clock::time_point last_timestamp_{};

  void advance_state(bool found);
  void set_target(Armor & armor, std::chrono::steady_clock::time_point t);
  bool update_target(std::vector<Armor> & armors, std::chrono::steady_clock::time_point t);
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TRACKER_HPP
