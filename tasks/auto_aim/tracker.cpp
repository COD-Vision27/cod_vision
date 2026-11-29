#include "tracker.hpp"

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>
#include <tuple>

#include "tools/logger.hpp"
#include "tools/math_tools.hpp"

namespace auto_aim
{
namespace
{
auto rank(const Armor & armor)
{
  const cv::Point2f offset = armor.center - cv::Point2f(720, 540);
  return std::make_tuple(armor.priority, offset.ddot(offset));
}
}  // namespace

Tracker::Tracker(const std::string & config_path, Solver & solver)
: solver_(solver)
{
  auto yaml = YAML::LoadFile(config_path);
  enemy_color_ = (yaml["enemy_color"].as<std::string>() == "red") ? Color::red : Color::blue;
  max_dt_ = yaml["tracker_max_dt"].as<double>(0.1);
  if (!std::isfinite(max_dt_) || max_dt_ <= 0 || max_dt_ > 0.5) {
    throw std::invalid_argument("tracker_max_dt must be finite and in (0, 0.5] seconds");
  }
  initial_radius_variance_ = yaml["initial_radius_variance"].as<double>(1.0);
  initial_dr_variance_ = yaml["initial_dr_variance"].as<double>(1.0);
  initial_dz_variance_ = yaml["initial_dz_variance"].as<double>(1.0);
  for (double variance : {initial_radius_variance_, initial_dr_variance_, initial_dz_variance_}) {
    if (!std::isfinite(variance) || variance <= 0 || variance > 1) {
      throw std::invalid_argument("initial geometry variances must be finite and in (0, 1] m^2");
    }
  }
  acceleration_variance_ = yaml["acceleration_variance"].as<double>(100);
  angular_acceleration_variance_ = yaml["angular_acceleration_variance"].as<double>(400);
  for (double variance : {acceleration_variance_, angular_acceleration_variance_}) {
    if (!std::isfinite(variance) || variance <= 0) {
      throw std::invalid_argument("acceleration variances must be finite and positive");
    }
  }
  min_detect_count_ = yaml["min_detect_count"].as<int>();
  max_temp_lost_count_ = yaml["max_temp_lost_count"].as<int>();
  outpost_max_temp_lost_count_ = yaml["outpost_max_temp_lost_count"].as<int>();
}

std::string Tracker::state() const
{
  switch (state_) {
    case State::detecting: return "detecting";
    case State::tracking: return "tracking";
    case State::temp_lost: return "temp_lost";
    case State::lost: return "lost";
  }
  return "lost";
}

std::optional<Target> Tracker::track(
  std::vector<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  const auto dt = tools::delta_time(t, last_timestamp_);
  last_timestamp_ = t;
  if (state_ != State::lost && (dt <= 0 || dt > max_dt_)) {
    tools::logger()->warn("[Tracker] Invalid observation interval: {:.3f}s", dt);
    state_ = State::lost;
  }

  armors.erase(
    std::remove_if(armors.begin(), armors.end(),
      [this](const Armor & armor) { return armor.color != enemy_color_; }),
    armors.end());

  bool found = false;
  if (state_ == State::lost) {
    auto best = std::min_element(armors.begin(), armors.end(),
      [](const Armor & a, const Armor & b) { return rank(a) < rank(b); });
    if (best != armors.end()) {
      set_target(*best, t);
      found = true;
    }
  } else {
    found = update_target(armors, t);
  }
  advance_state(found);

  if (state_ != State::lost && target_->diverged()) {
    tools::logger()->debug("[Tracker] Target diverged!");
    state_ = State::lost;
  }

  if (state_ != State::lost) {
    const auto & ekf = target_->ekf();
    const auto failures = std::accumulate(
      ekf.recent_nis_failures.begin(), ekf.recent_nis_failures.end(), 0);
    if (failures >= 0.4 * ekf.window_size) {
      tools::logger()->debug("[Tracker] Target failed the NIS convergence check");
      state_ = State::lost;
    }
  }

  if (state_ == State::lost) target_.reset();
  return target_;
}

void Tracker::advance_state(bool found)
{
  switch (state_) {
    case State::lost:
      if (found) {
        state_ = State::detecting;
        detect_count_ = 1;
      }
      break;
    case State::detecting:
      if (!found) state_ = State::lost;
      else if (++detect_count_ >= min_detect_count_) state_ = State::tracking;
      break;
    case State::tracking:
      if (!found) {
        state_ = State::temp_lost;
        temp_lost_count_ = 1;
      }
      break;
    case State::temp_lost:
      if (found) state_ = State::tracking;
      else {
        const int limit = target_->name == ArmorName::outpost ?
          outpost_max_temp_lost_count_ : max_temp_lost_count_;
        if (++temp_lost_count_ > limit) state_ = State::lost;
      }
      break;
  }
}

void Tracker::set_target(Armor & armor, std::chrono::steady_clock::time_point t)
{
  solver_.solve(armor);
  if (armor.name == ArmorName::outpost) {
    const Eigen::VectorXd covariance{{1, 64, 1, 64, 1, 81, 0.4, 100, 1e-4, 0, 0}};
    target_.emplace(armor, t, 0.2765, 3, covariance);
  } else if (armor.name == ArmorName::base) {
    const Eigen::VectorXd covariance{{1, 64, 1, 64, 1, 64, 0.4, 100, 1e-4, 0, 0}};
    target_.emplace(armor, t, 0.3205, 3, covariance);
  } else {
    const bool balance = armor.type == ArmorType::big &&
      (armor.name == ArmorName::three || armor.name == ArmorName::four || armor.name == ArmorName::five);
    const Eigen::VectorXd covariance{{1, 64, 1, 64, 1, 64, 0.4, 100,
      initial_radius_variance_, initial_dr_variance_, initial_dz_variance_}};
    target_.emplace(armor, t, 0.2, balance ? 2 : 4, covariance,
      acceleration_variance_, angular_acceleration_variance_);
  }
}

bool Tracker::update_target(std::vector<Armor> & armors, std::chrono::steady_clock::time_point t)
{
  target_->predict(t);
  Armor * first = nullptr;
  std::vector<Armor *> matches;
  for (auto & armor : armors) {
    if (armor.name != target_->name || armor.type != target_->armor_type) continue;
    if (!first) first = &armor;
    else {
      if (matches.empty()) matches.push_back(first);
      matches.push_back(&armor);
    }
  }
  if (!first) return false;

  if (matches.empty()) {
    solver_.solve(*first);
    target_->update(*first);
    return true;
  }

  // Sequential EKF updates depend on their order. Rank only the observations
  // that will be fused, keeping the original order for identical ranks.
  std::stable_sort(matches.begin(), matches.end(),
    [](const Armor * a, const Armor * b) { return rank(*a) < rank(*b); });
  for (auto * armor : matches) {
    solver_.solve(*armor);
    target_->update(*armor);
  }
  return true;
}

}  // namespace auto_aim
