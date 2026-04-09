// SPDX-License-Identifier: GPL-3.0

#include "viro_localization/mcl/motionModel.hpp"

#include <algorithm>
#include <iostream>

namespace mcl
{

MotionModel::MotionModel(
  double alpha1, double alpha2, double alpha3,
  double alpha4)
: alpha1_(alpha1),
  alpha2_(alpha2),
  alpha3_(alpha3),
  alpha4_(alpha4),
  engine_(seed_gen_())
{
}

void MotionModel::update(
  std::vector<Particle> & particles, double reference_yaw, double delta_x, double delta_y,
  double delta_yaw)
{
  update(particles, reference_yaw, MotionDelta{delta_x, delta_y, delta_yaw});
}

void MotionModel::update(
  std::vector<Particle> & particles, double reference_yaw, const MotionDelta & delta)
{
  applyUpdate(particles, reference_yaw, delta);
}

void MotionModel::applyUpdate(
  std::vector<Particle> & particles, double reference_yaw, const MotionDelta & delta)
{
  if (particles.empty()) {
    return;
  }

  // Translation magnitude in the plane.
  const double delta_trans = std::hypot(delta.x, delta.y);

  // In the classical differential motion model (Probabilistic Robotics, Thrun et al.):
  //   1) rotate by delta_rotate_1 (from reference_yaw to the direction of motion)
  //   2) translate forward by delta_trans
  //   3) rotate by delta_rotate_2 (remaining rotation to reach delta_yaw)
  // 0.01m is a reasonable threshold to distinguish between translation and jitter
  const double delta_rotate_1 =
    (delta_trans < 0.01) ? 0.0 : diffMinAngle(std::atan2(delta.y, delta.x), reference_yaw);

  const double delta_rotate_2 = diffMinAngle(delta.yaw, delta_rotate_1);

  // Noise angle components used for variance calculation.
  // We use the absolute angular differences for consistency.
  const double delta_rotate_1_noise = std::fabs(delta_rotate_1);
  const double delta_rotate_2_noise = std::fabs(delta_rotate_2);

  for (auto & particle : particles) {
    // Standard deviations for the random noise terms (Probabilistic Robotics eq 5.13).
    // alpha1, alpha2: rotation noise coefficients
    // alpha3, alpha4: translation noise coefficients
    const double sigma_rot1 = std::sqrt(
      alpha1_ * delta_rotate_1_noise * delta_rotate_1_noise +
      alpha2_ * delta_trans * delta_trans);

    const double sigma_trans = std::sqrt(
      alpha3_ * delta_trans * delta_trans +
      alpha4_ * delta_rotate_1_noise * delta_rotate_1_noise +
      alpha4_ * delta_rotate_2_noise * delta_rotate_2_noise);

    const double sigma_rot2 = std::sqrt(
      alpha1_ * delta_rotate_2_noise * delta_rotate_2_noise +
      alpha2_ * delta_trans * delta_trans);

    // We add Gaussian noise to each motion component.
    const double delta_rotate_1_hat = delta_rotate_1 + drawNoise(sigma_rot1);
    const double delta_trans_hat = delta_trans + drawNoise(sigma_trans);
    const double delta_rotate_2_hat = delta_rotate_2 + drawNoise(sigma_rot2);

    // Update the particle pose in the world (map) frame.
    // The particle first rotates, then moves, then finishes rotation.
    particle.pose.position.x +=
      delta_trans_hat * std::cos(particle.pose.euler.yaw + delta_rotate_1_hat);

    particle.pose.position.y +=
      delta_trans_hat * std::sin(particle.pose.euler.yaw + delta_rotate_1_hat);

    particle.pose.euler.yaw = normalizeAngle(
      particle.pose.euler.yaw + delta_rotate_1_hat + delta_rotate_2_hat);
  }
}

double MotionModel::drawNoise(double sigma)
{
  if (sigma <= 0.0) {
    return 0.0;
  }

  std::normal_distribution<double> dist(0.0, sigma);
  return dist(engine_);
}

double MotionModel::diffMinAngle(double angle1, double angle2) const
{
  const double a1 = normalizeAngle(angle1);
  const double a2 = normalizeAngle(angle2);

  double diff = a1 - a2;
  diff = normalizeAngle(diff);

  return diff;
}

void MotionModel::getDelta(
  double & delta_x, double & delta_y, double & delta_yaw, double current_x, double past_x,
  double current_y, double past_y, double current_yaw, double past_yaw) const
{
  delta_x = current_x - past_x;
  delta_y = current_y - past_y;
  delta_yaw = diffMinAngle(current_yaw, past_yaw);
}

}  // namespace mcl