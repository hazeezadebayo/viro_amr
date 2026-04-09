#ifndef VIRO_HARDWARE_INTERFACE__SERIAL_COMMUNICATOR_HPP_
#define VIRO_HARDWARE_INTERFACE__SERIAL_COMMUNICATOR_HPP_

#include <string>
#include <vector>
#include "viro_hardware_interface/communicator.hpp"

namespace viro_hardware
{

/**
 * @brief Serial implementation of the Communicator interface.
 * 
 * Strict CRUD: Only handles string formatting and raw serial I/O.
 * No knowledge of robot kinematics or wheel dimensions.
 */
class SerialCommunicator : public Communicator
{
public:
  SerialCommunicator(const std::string & port, int baud_rate);
  virtual ~SerialCommunicator();

  bool connect() override;
  void disconnect() override;
  bool read_values(WheelData & wheel_data, ImuData & imu_data) override;
  bool write_values(double val_1, double val_2) override;

private:
  std::string port_;
  int baud_rate_;

  int serial_fd_ = -1;
  std::string serial_buffer_;
};

}  // namespace viro_hardware

#endif  // VIRO_HARDWARE_INTERFACE__SERIAL_COMMUNICATOR_HPP_
