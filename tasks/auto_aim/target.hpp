#ifndef AUTO_AIM__TARGET_HPP
#define AUTO_AIM__TARGET_HPP

#include <Eigen/Dense>
#include <chrono>
#include <vector>

#include "armor.hpp"
#include "tools/extended_kalman_filter.hpp"

namespace auto_aim
{

class Target
{
public:
  ArmorName name;
  ArmorType armor_type;
  int last_id;  // debug only

  Target(
    const Armor & armor, std::chrono::steady_clock::time_point t, double radius, int armor_num,
    Eigen::VectorXd P0_dig, double acceleration_variance = 100,
    double angular_acceleration_variance = 400);
  Target(double x, double vyaw, double radius, double h);

  void predict(std::chrono::steady_clock::time_point t);
  void predict(double dt);
  void update(const Armor & armor);

  const Eigen::VectorXd & ekf_x() const;
  const tools::ExtendedKalmanFilter & ekf() const;
  // Read-only rollout for Planner. Does not propagate covariance or modify the
  // observation timestamp/filter; Tracker must continue using predict().
  std::vector<Eigen::Vector4d> armor_xyza_list(double dt = 0.0) const;
  Eigen::Vector4d closest_armor(double dt = 0.0) const;

  bool diverged() const;


private:
  double acceleration_variance_ = 100;
  double angular_acceleration_variance_ = 400;
  int armor_num_;
  int update_count_;

  bool outpost_converged_ = false;

  tools::ExtendedKalmanFilter ekf_;
  std::chrono::steady_clock::time_point t_;

  Eigen::Vector4d center_at(double dt) const;
  Eigen::Vector4d armor_at(const Eigen::Vector4d & center, int id) const;

  void update_ypda(const Armor & armor, int id);  // yaw pitch distance angle

  Eigen::Vector3d h_armor_xyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd h_jacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__TARGET_HPP
