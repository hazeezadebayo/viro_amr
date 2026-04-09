// SPDX-License-Identifier: GPL-3.0

#ifndef VIRO_LOCALIZATION__SCAN_HPP_
#define VIRO_LOCALIZATION__SCAN_HPP_

#include <vector>

/**
 * @brief Minimal laser scan description used by the observation model.
 *
 * This is intentionally simple so that students can see exactly which
 * scan parameters matter for the math.
 */
struct Scan
{
  float angle_min{0.0F};
  float angle_max{0.0F};
  float angle_increment{0.0F};
  float range_min{0.0F};
  float range_max{0.0F};
  std::vector<float> ranges;
};

#endif  // VIRO_LOCALIZATION__SCAN_HPP_