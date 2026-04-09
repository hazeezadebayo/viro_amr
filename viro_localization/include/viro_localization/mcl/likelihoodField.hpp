// SPDX-License-Identifier: GPL-3.0

#ifndef VIRO_LOCALIZATION__LVIROLIHOODFIELD_HPP_
#define VIRO_LOCALIZATION__LVIROLIHOODFIELD_HPP_

#include <cstdint>
#include <iostream>
#include <vector>

namespace mcl
{

/**
 * @brief Likelihood field built from an occupancy grid map.
 *
 * A likelihood field converts a binary-ish obstacle map into a smooth
 * probability field. Cells near obstacles get high probability, and
 * cells far from obstacles get low probability.
 *
 * The field is stored as probabilities in the range [0, 1].
 *
 * Backward compatibility note:
 * Some existing code accesses width_, height_, resolution_, origin_x_,
 * origin_y_, and data_ directly. Those members are kept public here so
 * that the current ROS node can keep working without changing CMake.
 */
class LikelihoodField
{
public:
  LikelihoodField(
    double likelihood_dist, uint32_t width, uint32_t height, double resolution, double origin_x,
    double origin_y, std::vector<int8_t> data);

  ~LikelihoodField() = default;

  /**
   * @brief Build the full likelihood field from the raw occupancy map.
   *
   * The method starts with a very small baseline probability everywhere,
   * then spreads obstacle influence around each occupied cell.
   */
  void createLikelihoodField();

  /**
   * @brief Spread obstacle influence from one occupied cell to nearby cells.
   *
   * @param map_x Obstacle cell x index.
   * @param map_y Obstacle cell y index.
   */
  void calculateLikelihood(uint32_t map_x, uint32_t map_y);

  /**
   * @brief Gaussian probability density for a distance value.
   *
   * This is the core mathematics behind the likelihood field:
   * the nearer a point is to an obstacle, the larger the probability.
   *
   * @param stochastic_variable Distance value.
   * @param likelihood_dist Influence distance in meters.
   * @return Probability density value.
   */
  double calculateProb(double stochastic_variable, double likelihood_dist) const;

  /**
   * @brief Normalize a probability density so that the maximum becomes 100.
   *
   * This is useful when we want to convert the field into an occupancy-grid-like
   * integer format for visualization.
   */
  double normalizePdf(double max_pdf, double pdf);

  /**
   * @brief Export the likelihood field as occupancy-grid style int8 data.
   *
   * Values are scaled into [0, 100].
   */
  void getLikelihoodField(std::vector<int8_t> & data) const;

  /**
   * @brief Get probability at a grid cell.
   */
  double getProbabilityAtCell(int32_t map_x, int32_t map_y) const;

  /**
   * @brief Get probability at a world coordinate in meters.
   */
  double getProbabilityAtWorld(double x, double y) const;

  /**
   * @brief Convert a world coordinate to a cell x index.
   */
  int32_t worldToMapX(double x) const;

  /**
   * @brief Convert a world coordinate to a cell y index.
   */
  int32_t worldToMapY(double y) const;

  /**
   * @brief Return true if the cell coordinate is inside the map.
   */
  bool isInsideMap(int32_t map_x, int32_t map_y) const;

  /**
   * @brief Convert a cell coordinate to a 1D index in row-major storage.
   */
  std::size_t indexOf(uint32_t map_x, uint32_t map_y) const;

  /**
   * @brief Radius in cells used during obstacle spreading.
   */
  uint32_t radiusInCells() const;

  // --------------------------------------------------------------------------
  // Backward-compatible public members
  // --------------------------------------------------------------------------

  double likelihood_dist_;   ///< Influence distance in meters.
  uint32_t width_;           ///< Map width in cells.
  uint32_t height_;          ///< Map height in cells.
  double resolution_;        ///< Map resolution in meters per cell.
  double origin_x_;          ///< Map origin x in meters.
  double origin_y_;          ///< Map origin y in meters.
  std::vector<double> data_; ///< Likelihood probability field in [0, 1].

private:
  std::vector<int8_t> raw_map_data_; ///< Raw occupancy grid data from the map.

  static constexpr double kProbabilityFloor = 1.0e-10;
  static constexpr double kPi = 3.14159265358979323846;

  double maxPdfForDistance(double likelihood_dist) const;
};

}  // namespace mcl

#endif  // VIRO_LOCALIZATION__LVIROLIHOODFIELD_HPP_