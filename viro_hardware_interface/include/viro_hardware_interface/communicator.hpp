#ifndef VIRO_HARDWARE_INTERFACE__COMMUNICATOR_HPP_
#define VIRO_HARDWARE_INTERFACE__COMMUNICATOR_HPP_

#include <string>
#include <vector>
#include <cstdint>

namespace viro_hardware
{

/**
 * @brief Structure to hold IMU data received from the hardware.
 * 
 * Contains raw/pre-filtered data from the sensor.
 */
struct ImuData
{
  double qx = 0.0;
  double qy = 0.0;
  double qz = 0.0;
  double qw = 1.0;
  double gx = 0.0;
  double gy = 0.0;
  double gz = 0.0;
  double ax = 0.0;
  double ay = 0.0;
  double az = 0.0;
  bool present = false;
};

/**
 * @brief Structure to hold raw wheel encoder data from the hardware.
 * 
 * This follows the 'CRUD' pattern where we only transport raw state values.
 */
struct WheelData
{
  int64_t left_ticks = 0;
  int64_t right_ticks = 0;
};

/**
 * @brief Abstract Base Class for hardware communication.
 * 
 * This interface defines a strict 'Data Access' layer. All mathematical 
 * orchestration (kinematics, unit conversion) is handled by the caller.
 */
class Communicator
{
public:
  virtual ~Communicator() = default;

  /**
   * @brief Establish connection to the hardware.
   * @return true if successful, false otherwise.
   */
  virtual bool connect() = 0;

  /**
   * @brief Close the connection to the hardware.
   */
  virtual void disconnect() = 0;

  /**
   * @brief Read raw state data from the hardware.
   * @param[out] wheel_data Updated raw wheel ticks.
   * @param[out] imu_data Updated raw IMU readings (if present).
   * @return true if communication succeeded, false otherwise.
   */
  virtual bool read_values(WheelData & wheel_data, ImuData & imu_data) = 0;

  /**
   * @brief Write command data to the hardware.
   * @param[in] val_1 First command value (e.g., left speed in m/s).
   * @param[in] val_2 Second command value (e.g., right speed in m/s).
   * @return true if command was sent successfully, false otherwise.
   */
  virtual bool write_values(double val_1, double val_2) = 0;
};

}  // namespace viro_hardware

#endif  // VIRO_HARDWARE_INTERFACE__COMMUNICATOR_HPP_
