#ifndef VIRO_HARDWARE_INTERFACE__VIRO_HARDWARE_INTERFACE_HPP_
#define VIRO_HARDWARE_INTERFACE__VIRO_HARDWARE_INTERFACE_HPP_

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/node_interfaces/lifecycle_node_interface.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "sensor_msgs/msg/imu.hpp"

#include "viro_hardware_interface/communicator.hpp"

namespace viro_hardware
{

/**
 * @brief Viro AMR Hardware Interface.
 * 
 * Central Orchestrator: Handles all kinematics, unit conversions, and odometry estimation.
 */
class ViroHardwareInterface : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(ViroHardwareInterface)

  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  hardware_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_cleanup(const rclcpp_lifecycle::State & previous_state) override;
  hardware_interface::CallbackReturn on_error(const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type read(const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  // Communication Backend (Strict CRUD)
  std::unique_ptr<Communicator> comm_;

  // Physical Properties (Orchestration Params)
  std::string port_;
  int baud_rate_;
  double wheel_radius_;
  int ticks_per_rev_;

  // Joint and Sensor Names
  std::string left_wheel_name_;
  std::string right_wheel_name_;
  std::string imu_name_;

  // State Containers (Joint Positions/Velocities in SI units)
  double left_pos_ = 0.0;
  double right_pos_ = 0.0;
  double left_vel_ = 0.0;
  double right_vel_ = 0.0;

  // Captured Raw State (from CRUD layer)
  WheelData raw_wheel_state_;
  WheelData raw_wheel_prev_state_;
  ImuData raw_imu_state_;
  
  // Command Buffers (in rad/s)
  double cmd_left_vel_ = 0.0;
  double cmd_right_vel_ = 0.0;

  // IMU Publisher
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  bool has_imu_ = false;
  bool connected_ = false;
  rclcpp::Clock steady_clock_{RCL_STEADY_TIME};
};

}  // namespace viro_hardware

#endif  // VIRO_HARDWARE_INTERFACE__VIRO_HARDWARE_INTERFACE_HPP_
