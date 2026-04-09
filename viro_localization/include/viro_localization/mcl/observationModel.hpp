// SPDX-License-Identifier: GPL-3.0

#ifndef VIRO_LOCALIZATION__OBSERVATIONMODEL_HPP_
#define VIRO_LOCALIZATION__OBSERVATIONMODEL_HPP_

#include "viro_localization/mcl/likelihoodField.hpp"
#include "viro_localization/mcl/particle.hpp"
#include "viro_localization/mcl/scan.hpp"

#include <cmath>
#include <memory>
#include <vector>

namespace mcl
{

/**
 * @brief Observation model for a laser scanner.
 *
 * For each particle, we predict where every laser beam should end.
 * Then we ask the likelihood field how likely those end points are.
 */
class ObservationModel
{
public:
  ObservationModel(
    std::shared_ptr<mcl::LikelihoodField> likelihood_field, float angle_min, float angle_max,
    float angle_increment, float range_min, float range_max,
    bool publish_particles_scan_match_point,
    double lidar_x = 0.0, double lidar_y = 0.0, double lidar_yaw = 0.0);

  ~ObservationModel() = default;

  /**
   * @brief Store the scan geometry parameters.
   */
  void initScan(
    float angle_min, float angle_max, float angle_increment, float range_min,
    float range_max);

  /**
   * @brief Copy scan data into the internal scan structure.
   */
  void setScan(const std::vector<float> & scan_data);

  /**
   * @brief Update particle weights using a new laser scan.
   */
  void update(std::vector<Particle> & particles, const std::vector<float> & scan_data);

  /**
   * @brief Calculate the weight score for one particle.
   */
  double calculateParticleWeight(const Particle & p);

  /**
   * @brief Query the likelihood field for a world point.
   */
  double getProbFromLikelihoodMap(double x, double y);

  /**
   * @brief Convert degrees to radians.
   */
  static double getRadian(double degree)
  {
    return degree * M_PI / 180.0;
  }

  std::shared_ptr<mcl::LikelihoodField> likelihood_field_;
  Scan scan_;

  double marginal_likelihood_{0.0};
  std::vector<std::vector<double>> particles_scan_match_point_;
  bool publish_particles_scan_match_point_{false};

  // Lidar pose relative to robot base.
  double lidar_x_{0.0};
  double lidar_y_{0.0};
  double lidar_yaw_{0.0};

private:
  static constexpr double kProbabilityFloor = 1.0e-10;
};

}  // namespace mcl

#endif  // VIRO_LOCALIZATION__OBSERVATIONMODEL_HPP_