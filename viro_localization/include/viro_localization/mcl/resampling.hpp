// SPDX-License-Identifier: GPL-3.0

#ifndef VIRO_LOCALIZATION__RESAMPLING_HPP_
#define VIRO_LOCALIZATION__RESAMPLING_HPP_

#include "viro_localization/mcl/particle.hpp"

#include <random>
#include <vector>

namespace mcl
{

/**
 * @brief Systematic resampling for particle filters.
 *
 * Particles with larger weights are more likely to survive.
 * This class keeps the resampling step reusable and easy to teach.
 */
class Resampling
{
public:
  explicit Resampling(int particle_size);
  ~Resampling() = default;

  /**
   * @brief Normalize and resample the particles.
   */
  void resampling(std::vector<Particle> & particles);

  /**
   * @brief Systematic resampling step.
   */
  void systematicSampling(std::vector<Particle> & particles);

  /**
   * @brief Random start point for systematic resampling.
   */
  double calculateSystematicSamplingStart(double random_max);

  /**
   * @brief Distance between successive systematic samples.
   */
  double calculateSystematicSamplingStep();

  /**
   * @brief Normalize the particle weights so they sum to one.
   */
  void normalize(std::vector<Particle> & particles);

  /**
   * @brief Compute the effective sample size.
   *
   * This is useful for deciding whether resampling is needed.
   */
  double effectiveSampleSize(const std::vector<Particle> & particles) const;

  std::random_device seed_gen_;
  std::mt19937 engine_;

  long unsigned int particle_size_;
};

}  // namespace mcl

#endif  // VIRO_LOCALIZATION__RESAMPLING_HPP_