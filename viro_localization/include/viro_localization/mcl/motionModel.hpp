// SPDX-License-Identifier: GPL-3.0

#ifndef VIRO_LOCALIZATION__MOTIONMODEL_HPP_
#define VIRO_LOCALIZATION__MOTIONMODEL_HPP_

#include "viro_localization/mcl/particle.hpp"

#include <cmath>
#include <random>
#include <vector>

namespace mcl
{

/**
 * @brief A planar motion increment.
 *
 * Any source that can estimate pose change can fill this structure:
 * odometry, wheel encoders, VIO, or a fused state estimator.
 */
struct MotionDelta
{
  double x{0.0};   ///< Translation in x [m].
  double y{0.0};   ///< Translation in y [m].
  double yaw{0.0}; ///< Rotation about z [rad].
};

/**
 * @brief Probabilistic motion model for a particle filter.
 *
 * The model says that movement is never perfectly exact. Each particle
 * receives a slightly different noisy version of the measured motion.
 */
class MotionModel
{
public:
  MotionModel(
    double alpha1, double alpha2, double alpha3,
    double alpha4);

  ~MotionModel() = default;

  /**
   * @brief Update all particles using a measured motion increment.
   *
   * This is the main entry point for motion prediction.
   * It is intentionally generic so that the same function can later
   * consume VIO motion increments as easily as wheel odometry.
   *
   * @param particles Particle set to update.
   * @param current_pose_yaw Current robot yaw used as a reference frame.
   * @param delta_x Measured x translation in world/odom frame.
   * @param delta_y Measured y translation in world/odom frame.
   * @param delta_yaw Measured yaw change.
   */
  void update(
    std::vector<Particle> & particles, double reference_yaw, double delta_x, double delta_y,
    double delta_yaw);

  /**
   * @brief Same as update(), but the motion is passed as a structure.
   */
  void update(
    std::vector<Particle> & particles, double reference_yaw, const MotionDelta & delta);

  /**
   * @brief Draw zero-mean Gaussian noise with standard deviation sigma.
   */
  double drawNoise(double sigma);

  /**
   * @brief Return the smallest signed angular difference between angle1 and angle2.
   */
  double diffMinAngle(double angle1, double angle2) const;

  /**
   * @brief Compute the motion increment between two poses.
   *
   * This helper is useful when a source such as odometry or VIO provides
   * two poses instead of a direct delta.
   */
  void getDelta(
    double & delta_x, double & delta_y, double & delta_yaw, double current_x, double past_x,
    double current_y, double past_y, double current_yaw, double past_yaw) const;

  /**
   * @brief Normalize an angle to the range [-pi, pi).
   */
  static double normalizeAngle(double yaw)
  {
    return std::atan2(std::sin(yaw), std::cos(yaw));
  }

  double alpha1_; ///< Noise coefficient for rotation/rotation coupling.
  double alpha2_; ///< Noise coefficient for rotation/translation coupling.
  double alpha3_; ///< Noise coefficient for translation/translation coupling.
  double alpha4_; ///< Noise coefficient for translation/rotation coupling.

  std::random_device seed_gen_;
  std::default_random_engine engine_;

private:
  /**
   * @brief Shared implementation used by the two update() overloads.
   */
  void applyUpdate(
    std::vector<Particle> & particles, double reference_yaw, const MotionDelta & delta);
};

}  // namespace mcl

#endif  // VIRO_LOCALIZATION__MOTIONMODEL_HPP_