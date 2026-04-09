// SPDX-License-Identifier: GPL-3.0

#ifndef VIRO_LOCALIZATION__PARTICLE_HPP_
#define VIRO_LOCALIZATION__PARTICLE_HPP_

#include <cstddef>

namespace mcl
{

/**
 * @brief A 2D point in meters.
 *
 * We keep the structure extremely small and easy to read because
 * the goal is to teach localization, not to hide geometry inside
 * a complicated class hierarchy.
 */
struct Point
{
  double x{0.0};
  double y{0.0};
};

/**
 * @brief A 2D heading represented only by yaw.
 *
 * For a ground robot, roll and pitch are usually not needed in
 * basic Monte Carlo Localization, so this struct keeps only yaw.
 */
struct Euler
{
  double yaw{0.0};
};

/**
 * @brief A 2D pose: position + heading.
 */
struct Pose
{
  Point position{};
  Euler euler{};
};

/**
 * @brief One hypothesis about where the robot might be.
 *
 * - pose   : the guessed robot pose
 * - weight : how believable this particle is
 */
struct Particle
{
  Pose pose{};
  double weight{0.0};
};

}  // namespace mcl

#endif  // VIRO_LOCALIZATION__PARTICLE_HPP_