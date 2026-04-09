// SPDX-License-Identifier: GPL-3.0

#include "viro_localization/mcl/observationModel.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mcl
{

ObservationModel::ObservationModel(
  std::shared_ptr<mcl::LikelihoodField> likelihood_field, float angle_min, float angle_max,
  float angle_increment, float range_min, float range_max,
  bool publish_particles_scan_match_point,
  double lidar_x, double lidar_y, double lidar_yaw)
: likelihood_field_(std::move(likelihood_field)),
  marginal_likelihood_(0.0),
  publish_particles_scan_match_point_(publish_particles_scan_match_point),
  lidar_x_(lidar_x),
  lidar_y_(lidar_y),
  lidar_yaw_(lidar_yaw)
{
  initScan(angle_min, angle_max, angle_increment, range_min, range_max);
}

void ObservationModel::initScan(
  float angle_min, float angle_max, float angle_increment, float range_min, float range_max)
{
  scan_.angle_min = angle_min;
  scan_.angle_max = angle_max;
  scan_.angle_increment = angle_increment;
  scan_.range_min = range_min;
  scan_.range_max = range_max;
}

void ObservationModel::setScan(const std::vector<float> & scan_data)
{
  scan_.ranges = scan_data;
}

void ObservationModel::update(std::vector<Particle> & particles, const std::vector<float> & scan_data)
{
  if (particles.empty()) {
    marginal_likelihood_ = 0.0;
    particles_scan_match_point_.clear();
    return;
  }

  setScan(scan_data);

  particles_scan_match_point_.clear();

  double total_particle_score = 0.0;

  for (auto & particle : particles) {
    const double score = calculateParticleWeight(particle);
    particle.weight *= score;
    total_particle_score += particle.weight;
  }

  // 1. Mandatory Weight Normalization (Critical for Neff calculation)
  if (total_particle_score > 0.0) {
    const double inv_sum = 1.0 / total_particle_score;
    for (auto & particle : particles) {
      particle.weight *= inv_sum;
    }
  } else {
    // Fallback if all weights vanished
    const double uniform = 1.0 / static_cast<double>(particles.size());
    for (auto & particle : particles) {
      particle.weight = uniform;
    }
  }

  // Marginal likelihood calculation for monitoring
  marginal_likelihood_ = total_particle_score / static_cast<double>(particles.size());
}

double ObservationModel::calculateParticleWeight(const Particle & p)
{
  if (!likelihood_field_) {
    return 1.0;
  }

  double sum_probabilities = 0.0;
  std::size_t valid_hit_count = 0;

  // Each scan beam has an angle relative to the laser frame.
  // We sub-sample for speed and better signal sharpening.
  const std::size_t step = 5; 
  double beam_angle = scan_.angle_min;

  for (std::size_t i = 0; i < scan_.ranges.size(); i += step) {
    const float scan_range = scan_.ranges[i];
    const double current_beam_angle = beam_angle + static_cast<double>(i) * scan_.angle_increment;

    const bool valid_range =
      std::isfinite(scan_range) && scan_range >= scan_.range_min && scan_range <= scan_.range_max;

    if (!valid_range) {
      continue;
    }

    // 1. Calculate hit point in lidar frame
    const double hit_x_lidar = static_cast<double>(scan_range) * std::cos(current_beam_angle);
    const double hit_y_lidar = static_cast<double>(scan_range) * std::sin(current_beam_angle);

    // 2. Transform hit point from lidar frame to robot base frame
    const double hit_x_robot = lidar_x_ + hit_x_lidar * std::cos(lidar_yaw_) - hit_y_lidar * std::sin(lidar_yaw_);
    const double hit_y_robot = lidar_y_ + hit_x_lidar * std::sin(lidar_yaw_) + hit_y_lidar * std::cos(lidar_yaw_);

    // 3. Transform hit point from robot base frame to world (map) frame
    const double cos_yaw = std::cos(p.pose.euler.yaw);
    const double sin_yaw = std::sin(p.pose.euler.yaw);
    const double hit_x = p.pose.position.x + hit_x_robot * cos_yaw - hit_y_robot * sin_yaw;
    const double hit_y = p.pose.position.y + hit_x_robot * sin_yaw + hit_y_robot * cos_yaw;

    double hit_probability = getProbFromLikelihoodMap(hit_x, hit_y);
    
    // Sharpen the distribution by squaring the probability. 
    // This allows the filter to converge on the best match much faster.
    hit_probability = hit_probability * hit_probability;

    sum_probabilities += hit_probability;
    ++valid_hit_count;

    if (publish_particles_scan_match_point_ && i == 0) {
      particles_scan_match_point_.push_back({hit_x, hit_y});
    }
  }

  // If no valid beams exist, do not punish the particle.
  if (valid_hit_count == 0) {
    return 1.0;
  }

  // A simple and teachable score: average probability of the predicted hit points.
  return sum_probabilities / static_cast<double>(valid_hit_count);
}

double ObservationModel::getProbFromLikelihoodMap(double x, double y)
{
  if (!likelihood_field_) {
    return kProbabilityFloor;
  }

  return likelihood_field_->getProbabilityAtWorld(x, y);
}

}  // namespace mcl