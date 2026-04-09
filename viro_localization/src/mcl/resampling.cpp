// SPDX-License-Identifier: GPL-3.0

#include "viro_localization/mcl/resampling.hpp"

#include <algorithm>
#include <cmath>
#include <numeric>

namespace mcl
{

Resampling::Resampling(int particle_size)
: engine_(seed_gen_()), particle_size_(static_cast<long unsigned int>(std::max(1, particle_size)))
{
}

void Resampling::resampling(std::vector<Particle> & particles)
{
  if (particles.empty()) {
    return;
  }

  normalize(particles);
  systematicSampling(particles);
}

void Resampling::systematicSampling(std::vector<Particle> & particles)
{
  if (particles.empty()) {
    return;
  }

  const std::size_t n = particles.size();
  const double step = 1.0 / static_cast<double>(n);
  const double start = calculateSystematicSamplingStart(step);

  // Build the cumulative distribution function (CDF).
  std::vector<double> cdf(n, 0.0);
  double cumulative = 0.0;
  for (std::size_t i = 0; i < n; ++i) {
    cumulative += particles[i].weight;
    cdf[i] = cumulative;
  }

  // If numerical error makes the CDF slightly smaller than 1, clamp the last value.
  cdf.back() = 1.0;

  std::vector<Particle> new_particles;
  new_particles.reserve(n);

  std::size_t index = 0;

  for (std::size_t m = 0; m < n; ++m) {
    const double target = start + static_cast<double>(m) * step;

    while (index + 1 < n && target > cdf[index]) {
      ++index;
    }

    Particle selected = particles[index];
    selected.weight = step;  // After resampling, all particles start equally weighted.
    new_particles.push_back(selected);
  }

  particles = std::move(new_particles);
}

double Resampling::calculateSystematicSamplingStart(double random_max)
{
  std::uniform_real_distribution<double> real_number_generator(0.0, random_max);
  return real_number_generator(engine_);
}

double Resampling::calculateSystematicSamplingStep()
{
  if (particle_size_ == 0) {
    return 0.0;
  }

  return 1.0 / static_cast<double>(particle_size_);
}

void Resampling::normalize(std::vector<Particle> & particles)
{
  if (particles.empty()) {
    return;
  }

  double sum_weights = 0.0;
  for (const auto & particle : particles) {
    sum_weights += particle.weight;
  }

  // If all weights vanished, fall back to a uniform distribution.
  if (sum_weights <= 0.0) {
    const double uniform_weight = 1.0 / static_cast<double>(particles.size());
    for (auto & particle : particles) {
      particle.weight = uniform_weight;
    }
    return;
  }

  for (auto & particle : particles) {
    particle.weight /= sum_weights;
  }
}

double Resampling::effectiveSampleSize(const std::vector<Particle> & particles) const
{
  if (particles.empty()) {
    return 0.0;
  }

  double sum_sq = 0.0;
  for (const auto & particle : particles) {
    sum_sq += particle.weight * particle.weight;
  }

  if (sum_sq <= 0.0) {
    return 0.0;
  }

  return 1.0 / sum_sq;
}

}  // namespace mcl