// SPDX-License-Identifier: GPL-3.0

#include "viro_localization/mcl/mcl.hpp"

#include <algorithm>
#include <cmath>

namespace mcl
{

void Mcl::release_pointers()
{
  likelihood_field_.reset();
  motion_model_.reset();
  observation_model_.reset();
  resampling_.reset();
}

Mcl::Mcl(const MclConfig & config) : config_(config), engine_(seed_gen_())
{
  release_pointers();

  likelihood_field_ = std::make_shared<LikelihoodField>(
    config_.likelihood_dist, config_.map_width, config_.map_height, config_.map_resolution,
    config_.map_origin_x, config_.map_origin_y, config_.map_data);

  observation_model_ = std::make_shared<ObservationModel>(
    likelihood_field_, config_.scan_angle_min, config_.scan_angle_max,
    config_.scan_angle_increment, config_.scan_range_min, config_.scan_range_max,
    config_.publish_particles_scan_match_point);

  motion_model_ = std::make_shared<MotionModel>(
    config_.alpha1, config_.alpha2, config_.alpha3,
    config_.alpha4);

  resampling_ = std::make_shared<Resampling>(config_.particle_size);

  initParticles(config_.ini_pose_x, config_.ini_pose_y, config_.ini_pose_yaw, config_.particle_size);
}

Mcl::Mcl(
  double ini_pose_x, double ini_pose_y, double ini_pose_yaw, double alpha1,
  double alpha2, double alpha3, double alpha4,
  int particle_size, double likelihood_dist, uint32_t map_width, uint32_t map_height,
  double map_resolution, double map_origin_x, double map_origin_y, std::vector<int8_t> map_data,
  float scan_angle_min, float scan_angle_max, float scan_angle_increment, float scan_range_min,
  float scan_range_max, bool publish_particles_scan_match_point)
: Mcl(MclConfig{
    ini_pose_x, ini_pose_y, ini_pose_yaw, alpha1, alpha2,
    alpha3, alpha4, particle_size, likelihood_dist, map_width,
    map_height, map_resolution, map_origin_x, map_origin_y, std::move(map_data), scan_angle_min,
    scan_angle_max, scan_angle_increment, scan_range_min, scan_range_max,
    publish_particles_scan_match_point})
{
}

Mcl::~Mcl()
{
  release_pointers();
}

void Mcl::initParticles(
  double ini_pose_x, double ini_pose_y, double ini_pose_yaw, int particle_size)
{
  const int safe_particle_size = std::max(1, particle_size);
  const double inv_n = 1.0 / static_cast<double>(safe_particle_size);

  // Use Gaussian spread to ensure resampling can trigger immediately
  std::normal_distribution<double> dist_x(ini_pose_x, 0.2);
  std::normal_distribution<double> dist_y(ini_pose_y, 0.2);
  std::normal_distribution<double> dist_yaw(ini_pose_yaw, 0.1);

  particles_.clear();
  particles_.reserve(safe_particle_size);

  for (int i = 0; i < safe_particle_size; ++i) {
    Particle p;
    p.pose.position.x = dist_x(engine_);
    p.pose.position.y = dist_y(engine_);
    p.pose.euler.yaw = MotionModel::normalizeAngle(dist_yaw(engine_));
    p.weight = inv_n;
    particles_.push_back(p);
  }
}

void Mcl::getMeanParticle(Particle & particle) const
{
  Particle result;
  if (particles_.empty()) {
    particle = result;
    return;
  }

  // Weighted mean position.
  double sum_weights = 0.0;
  double mean_x = 0.0;
  double mean_y = 0.0;
  double sum_sin_yaw = 0.0;
  double sum_cos_yaw = 0.0;

  for (const auto & p : particles_) {
    const double w = p.weight;
    sum_weights += w;
    mean_x += p.pose.position.x * w;
    mean_y += p.pose.position.y * w;
    sum_sin_yaw += std::sin(p.pose.euler.yaw) * w;
    sum_cos_yaw += std::cos(p.pose.euler.yaw) * w;
  }

  if (sum_weights <= 0.0) {
    const double inv_n = 1.0 / static_cast<double>(particles_.size());
    mean_x = 0.0;
    mean_y = 0.0;
    sum_sin_yaw = 0.0;
    sum_cos_yaw = 0.0;
    for (const auto & p : particles_) {
      mean_x += p.pose.position.x * inv_n;
      mean_y += p.pose.position.y * inv_n;
      sum_sin_yaw += std::sin(p.pose.euler.yaw) * inv_n;
      sum_cos_yaw += std::cos(p.pose.euler.yaw) * inv_n;
    }
  } else {
    mean_x /= sum_weights;
    mean_y /= sum_weights;
    sum_sin_yaw /= sum_weights;
    sum_cos_yaw /= sum_weights;
  }

  result.pose.position.x = mean_x;
  result.pose.position.y = mean_y;
  result.pose.euler.yaw = std::atan2(sum_sin_yaw, sum_cos_yaw);
  result.weight = 1.0;

  particle = result;
}

void Mcl::predict(double reference_yaw, double delta_x, double delta_y, double delta_yaw)
{
  predict(reference_yaw, MotionDelta{delta_x, delta_y, delta_yaw});
}

void Mcl::predict(double reference_yaw, const MotionDelta & delta)
{
  if (motion_model_) {
    motion_model_->update(particles_, reference_yaw, delta);
  }
}

void Mcl::correct(const std::vector<float> & scan_data)
{
  if (observation_model_) {
    observation_model_->update(particles_, scan_data);
  }
}

void Mcl::resample()
{
  if (resampling_) {
    resampling_->resampling(particles_);
  }
}

void Mcl::step(
  double reference_yaw, double delta_x, double delta_y, double delta_yaw,
  const std::vector<float> & scan_data)
{
  predict(reference_yaw, delta_x, delta_y, delta_yaw);
  correct(scan_data);
  resample();
}

}  // namespace mcl