// SPDX-License-Identifier: GPL-3.0

#include "viro_localization/mcl/likelihoodField.hpp"

#include <algorithm>
#include <cmath>
#include <limits>

namespace mcl
{

LikelihoodField::LikelihoodField(
  double likelihood_dist, uint32_t width, uint32_t height, double resolution, double origin_x,
  double origin_y, std::vector<int8_t> data)
: likelihood_dist_(likelihood_dist),
  width_(width),
  height_(height),
  resolution_(resolution),
  origin_x_(origin_x),
  origin_y_(origin_y),
  data_(width * height, kProbabilityFloor),
  raw_map_data_(std::move(data))
{
  // Build the field immediately so the caller gets a ready-to-use model.
  createLikelihoodField();
}

void LikelihoodField::createLikelihoodField()
{
  // If the map is empty or inconsistent, there is nothing to build.
  if (width_ == 0 || height_ == 0) {
    data_.clear();
    return;
  }

  if (raw_map_data_.size() != static_cast<std::size_t>(width_ * height_)) {
    // Keep the object valid, but make the field harmless.
    // This is a common situation during startup or if map is incomplete.
    // We should log it.
    // Since this is not a ROS node, we use std::cerr.
    std::cerr << "LikelihoodField: Map data size mismatch! Data size: " << raw_map_data_.size()
              << ", expected: " << (width_ * height_) << " (" << width_ << "x" << height_ << ")" << std::endl;
    data_.assign(width_ * height_, kProbabilityFloor);
    return;
  }

  // Start with a very small probability everywhere.
  data_.assign(width_ * height_, kProbabilityFloor);

  // We interpret a cell value of 100 as a solid obstacle cell.
  // Unknown cells (-1) and free cells (0) are ignored here.
  for (uint32_t y = 0; y < height_; ++y) {
    for (uint32_t x = 0; x < width_; ++x) {
      const std::size_t idx = indexOf(x, y);
      if (raw_map_data_[idx] == 100) {
        calculateLikelihood(x, y);
      }
    }
  }

  // Make sure the floor probability is never exactly zero.
  for (double & value : data_) {
    if (value < kProbabilityFloor) {
      value = kProbabilityFloor;
    }
  }
}

void LikelihoodField::calculateLikelihood(uint32_t map_x, uint32_t map_y)
{
  if (resolution_ <= 0.0 || likelihood_dist_ <= 0.0) {
    return;
  }

  const double max_pdf = maxPdfForDistance(likelihood_dist_);
  const uint32_t search_radius = radiusInCells();

  // We examine a square window around the obstacle cell,
  // but only keep cells whose Euclidean distance is inside the radius.
  for (int32_t dy = -static_cast<int32_t>(search_radius);
       dy <= static_cast<int32_t>(search_radius); ++dy) {
    for (int32_t dx = -static_cast<int32_t>(search_radius);
         dx <= static_cast<int32_t>(search_radius); ++dx) {
      const int32_t nx = static_cast<int32_t>(map_x) + dx;
      const int32_t ny = static_cast<int32_t>(map_y) + dy;

      if (!isInsideMap(nx, ny)) {
        continue;
      }

      // Convert cell distance into meters.
      const double distance_m = std::hypot(static_cast<double>(dx) * resolution_,
                                           static_cast<double>(dy) * resolution_);

      if (distance_m > likelihood_dist_) {
        continue;
      }

      const double pdf = calculateProb(distance_m, likelihood_dist_);
      const double normalized_probability = normalizePdf(max_pdf, pdf);

      const std::size_t idx = indexOf(static_cast<uint32_t>(nx), static_cast<uint32_t>(ny));
      data_[idx] = std::max(data_[idx], normalized_probability);
    }
  }
}

double LikelihoodField::calculateProb(double stochastic_variable, double likelihood_dist) const
{
  // A Gaussian model is a natural way to say:
  // "The closer a laser hit is to an obstacle, the more likely it is."
  //
  // We choose sigma = likelihood_dist / 3 so that roughly 99.7% of the
  // Gaussian mass is within the radius if the user considers that radius
  // to be the meaningful influence distance.
  const double sigma = std::max(likelihood_dist / 3.0, 1.0e-9);

  const double coefficient = 1.0 / std::sqrt(2.0 * kPi * sigma * sigma);
  const double exponent = -(stochastic_variable * stochastic_variable) / (2.0 * sigma * sigma);

  return coefficient * std::exp(exponent);
}

double LikelihoodField::normalizePdf(double max_pdf, double pdf)
{
  if (max_pdf <= 0.0) {
    return kProbabilityFloor;
  }

  // We scale the PDF into [0, 1].
  const double value = pdf / max_pdf;
  return std::clamp(value, kProbabilityFloor, 1.0);
}

void LikelihoodField::getLikelihoodField(std::vector<int8_t> & data) const
{
  data.resize(data_.size());

  for (std::size_t i = 0; i < data_.size(); ++i) {
    const double clamped = std::clamp(data_[i], 0.0, 1.0);
    const int scaled = static_cast<int>(std::round(clamped * 100.0));
    data[i] = static_cast<int8_t>(std::clamp(scaled, 0, 100));
  }
}

double LikelihoodField::getProbabilityAtCell(int32_t map_x, int32_t map_y) const
{
  if (!isInsideMap(map_x, map_y)) {
    return kProbabilityFloor;
  }

  return data_[indexOf(static_cast<uint32_t>(map_x), static_cast<uint32_t>(map_y))];
}

double LikelihoodField::getProbabilityAtWorld(double x, double y) const
{
  const int32_t map_x = worldToMapX(x);
  const int32_t map_y = worldToMapY(y);

  if (!isInsideMap(map_x, map_y)) {
    return kProbabilityFloor;
  }

  return getProbabilityAtCell(map_x, map_y);
}

int32_t LikelihoodField::worldToMapX(double x) const
{
  if (resolution_ <= 0.0) {
    return -1;
  }

  return static_cast<int32_t>(std::floor((x - origin_x_) / resolution_));
}

int32_t LikelihoodField::worldToMapY(double y) const
{
  if (resolution_ <= 0.0) {
    return -1;
  }

  return static_cast<int32_t>(std::floor((y - origin_y_) / resolution_));
}

bool LikelihoodField::isInsideMap(int32_t map_x, int32_t map_y) const
{
  return map_x >= 0 && map_y >= 0 && map_x < static_cast<int32_t>(width_) &&
         map_y < static_cast<int32_t>(height_);
}

std::size_t LikelihoodField::indexOf(uint32_t map_x, uint32_t map_y) const
{
  return static_cast<std::size_t>(map_y) * static_cast<std::size_t>(width_) +
         static_cast<std::size_t>(map_x);
}

uint32_t LikelihoodField::radiusInCells() const
{
  if (resolution_ <= 0.0) {
    return 0U;
  }

  return static_cast<uint32_t>(std::ceil(likelihood_dist_ / resolution_));
}

double LikelihoodField::maxPdfForDistance(double likelihood_dist) const
{
  return calculateProb(0.0, likelihood_dist);
}

}  // namespace mcl