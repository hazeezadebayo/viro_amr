// SPDX-License-Identifier: GPL-3.0

#ifndef VIRO_LOCALIZATION__MCL_HPP_
#define VIRO_LOCALIZATION__MCL_HPP_

#include "viro_localization/mcl/likelihoodField.hpp"
#include "viro_localization/mcl/motionModel.hpp"
#include "viro_localization/mcl/observationModel.hpp"
#include "viro_localization/mcl/particle.hpp"
#include "viro_localization/mcl/resampling.hpp"

#include <cstdint>
#include <memory>
#include <random>
#include <vector>

namespace mcl
{

/**
 * @brief Configuration for a complete localization instance.
 *
 * Using a config object makes the system easier to extend later,
 * especially when a second motion source such as VIO is introduced.
 */
struct MclConfig
{
  double ini_pose_x{0.0};
  double ini_pose_y{0.0};
  double ini_pose_yaw{0.0};

  double alpha1{0.0};
  double alpha2{0.0};
  double alpha3{0.0};
  double alpha4{0.0};

  int particle_size{100};

  double likelihood_dist{0.3};

  uint32_t map_width{0};
  uint32_t map_height{0};
  double map_resolution{0.05};
  double map_origin_x{0.0};
  double map_origin_y{0.0};
  std::vector<int8_t> map_data;

  float scan_angle_min{0.0F};
  float scan_angle_max{0.0F};
  float scan_angle_increment{0.0F};
  float scan_range_min{0.0F};
  float scan_range_max{0.0F};

  bool publish_particles_scan_match_point{false};
};

/**
 * @brief Main Monte Carlo Localization engine.
 *
 * This class holds the four standard parts of MCL:
 * 1) likelihood field
 * 2) motion model
 * 3) observation model
 * 4) resampling
 *
 * The public API is intentionally simple so that other systems, including VIO-based
 * motion sources, can use it as a reusable localization back end.
 */
class Mcl
{
public:
  explicit Mcl(const MclConfig & config);

  Mcl(
    double ini_pose_x, double ini_pose_y, double ini_pose_yaw, double alpha1,
    double alpha2, double alpha3, double alpha4,
    int particle_size, double likelihood_dist, uint32_t map_width, uint32_t map_height,
    double map_resolution, double map_origin_x, double map_origin_y, std::vector<int8_t> map_data,
    float scan_angle_min, float scan_angle_max, float scan_angle_increment, float scan_range_min,
    float scan_range_max, bool publish_particles_scan_match_point);

  ~Mcl();

  /**
   * @brief Clear all components.
   */
  void release_pointers();

  /**
   * @brief Recreate the particle set around an initial pose.
   */
  void initParticles(
    double ini_pose_x, double ini_pose_y, double ini_pose_yaw, int particle_size);

  /**
   * @brief Estimate the current pose by taking the weighted mean of all particles.
   */
  void getMeanParticle(Particle & particle) const;

  /**
   * @brief Predict step: apply motion to the particles.
   *
   * This method is the one that will be easiest to reuse with VIO later.
   * VIO only needs to provide a motion delta in the same format.
   */
  void predict(double reference_yaw, double delta_x, double delta_y, double delta_yaw);

  /**
   * @brief Predict step using a motion delta structure.
   */
  void predict(double reference_yaw, const MotionDelta & delta);

  /**
   * @brief Correction step: update weights using a laser scan.
   */
  void correct(const std::vector<float> & scan_data);

  /**
   * @brief Resample the particle set.
   */
  void resample();

  /**
   * @brief Run one full MCL cycle.
   */
  void step(
    double reference_yaw, double delta_x, double delta_y, double delta_yaw,
    const std::vector<float> & scan_data);

  inline double getMarginalLikelihood() const
  {
    return observation_model_ ? observation_model_->marginal_likelihood_ : 0.0;
  }

  inline std::vector<std::vector<double>> getParticlesScanMatchPoint() const
  {
    return observation_model_ ? observation_model_->particles_scan_match_point_
                              : std::vector<std::vector<double>>{};
  }

  inline const std::vector<Particle> & getParticles() const
  {
    return particles_;
  }

  // --------------------------------------------------------------------------
  // Backward-compatible public members
  // --------------------------------------------------------------------------

  std::shared_ptr<LikelihoodField> likelihood_field_;
  std::shared_ptr<MotionModel> motion_model_;
  std::shared_ptr<ObservationModel> observation_model_;
  std::shared_ptr<Resampling> resampling_;

  std::vector<Particle> particles_;

private:
  MclConfig config_;
  
  // Random engine for initial spread
  std::random_device seed_gen_;
  mutable std::mt19937 engine_;
};

}  // namespace mcl

#endif  // VIRO_LOCALIZATION__MCL_HPP_