// on_init()      -> Read parameters            -> Unconfigured State
// on_configure() -> Establish Communication    -> Inactive State
// on_activate()  -> Engage Actuators           -> Active State
// on_deactivate()-> Disengage Actuators        -> Inactive State
// 
// In Active State: read() , write()

#include "viro_hardware_interface/viro_hardware_interface.hpp"

#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "viro_hardware_interface/serial_communicator.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace viro_hardware
{







hardware_interface::CallbackReturn ViroHardwareInterface::on_init(
  const hardware_interface::HardwareInfo & info)
{
  // 1. Initialize Base Class
  if (hardware_interface::SystemInterface::on_init(info) != hardware_interface::CallbackReturn::SUCCESS) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // 2. Fetch Hardware Parameters (Serial Config) from URDF
  // These are passed via the <hardware> tag
  port_ = info_.hardware_parameters.at("serial_port");
  baud_rate_ = std::stoi(info_.hardware_parameters.at("baud_rate"));
  wheel_radius_ = std::stod(info_.hardware_parameters.at("wheel_radius"));
  ticks_per_rev_ = std::stoi(info_.hardware_parameters.at("ticks_per_revolution"));

  // 3. Dynamic Joint Discovery
  // We expect exactly two joints for a diff-drive system. 
  // We can also allow the user to specify names via parameters.
  left_wheel_name_ = info_.hardware_parameters.count("left_wheel_name") ? 
                      info_.hardware_parameters.at("left_wheel_name") : "left_wheel_joint";
  right_wheel_name_ = info_.hardware_parameters.count("right_wheel_name") ? 
                       info_.hardware_parameters.at("right_wheel_name") : "right_wheel_joint";

  RCLCPP_INFO(rclcpp::get_logger("ViroHardwareInterface"), 
    "Mapping joints: Left -> %s, Right -> %s", left_wheel_name_.c_str(), right_wheel_name_.c_str());

  // 4. Dynamic Sensor Discovery (Optional IMU)
  imu_name_ = info_.hardware_parameters.count("imu_sensor_name") ? 
               info_.hardware_parameters.at("imu_sensor_name") : "imu_sensor";

  for (const auto & sensor : info_.sensors) {
    if (sensor.name == imu_name_) {
      has_imu_ = true;
      RCLCPP_INFO(rclcpp::get_logger("ViroHardwareInterface"), "Optional IMU sensor '%s' detected.", imu_name_.c_str());
      break;
    }
  }

  // Initialize Communicator Backend (Strict CRUD)
  // No physical parameters passed to the CRUD layer!
  comm_ = std::make_unique<SerialCommunicator>(port_, baud_rate_);

  return hardware_interface::CallbackReturn::SUCCESS;
}









hardware_interface::CallbackReturn ViroHardwareInterface::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!comm_->connect()) {
    RCLCPP_WARN(rclcpp::get_logger("ViroHardwareInterface"), 
      "Failed to connect to hardware on %s. Falling back to MOCK MODE (Ghost Drive).", port_.c_str());
    connected_ = false;
    return hardware_interface::CallbackReturn::SUCCESS;
  }

  RCLCPP_INFO(rclcpp::get_logger("ViroHardwareInterface"), "Successfully connected to hardware on %s.", port_.c_str());
  connected_ = true;
  return hardware_interface::CallbackReturn::SUCCESS;
}








hardware_interface::CallbackReturn ViroHardwareInterface::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("ViroHardwareInterface"), "Activating hardware interface...");
  
  // Reset Orchestration States
  left_pos_ = 0.0;
  right_pos_ = 0.0;
  left_vel_ = 0.0;
  right_vel_ = 0.0;
  raw_wheel_state_ = WheelData();
  raw_wheel_prev_state_ = WheelData();
  raw_imu_state_ = ImuData();
  cmd_left_vel_ = 0.0;
  cmd_right_vel_ = 0.0;

  // Initialize a publisher for the IMU if present
  if (has_imu_) {
    imu_pub_ = rclcpp::Node::make_shared("viro_imu_bridge")->create_publisher<sensor_msgs::msg::Imu>("/imu", 10);
  }

  RCLCPP_INFO(rclcpp::get_logger("ViroHardwareInterface"), "Hardware Activated.");
  return hardware_interface::CallbackReturn::SUCCESS;
}









hardware_interface::CallbackReturn ViroHardwareInterface::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("ViroHardwareInterface"), "Deactivating hardware interface...");
  
  // Send stop command
  comm_->write_values(0.0, 0.0);
  
  return hardware_interface::CallbackReturn::SUCCESS;
}







hardware_interface::CallbackReturn ViroHardwareInterface::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_INFO(rclcpp::get_logger("ViroHardwareInterface"), "Cleaning up hardware...");
  comm_->disconnect();
  return hardware_interface::CallbackReturn::SUCCESS;
}




hardware_interface::CallbackReturn ViroHardwareInterface::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  RCLCPP_ERROR(rclcpp::get_logger("ViroHardwareInterface"), "Hardware interface entered ERROR state.");
  comm_->disconnect();
  return hardware_interface::CallbackReturn::SUCCESS;
}

std::vector<hardware_interface::StateInterface> ViroHardwareInterface::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> state_interfaces;

  state_interfaces.emplace_back(left_wheel_name_, hardware_interface::HW_IF_POSITION, &left_pos_);
  state_interfaces.emplace_back(left_wheel_name_, hardware_interface::HW_IF_VELOCITY, &left_vel_);
  state_interfaces.emplace_back(right_wheel_name_, hardware_interface::HW_IF_POSITION, &right_pos_);
  state_interfaces.emplace_back(right_wheel_name_, hardware_interface::HW_IF_VELOCITY, &right_vel_);

  // Optional IMU State Interfaces
  if (has_imu_) {
    state_interfaces.emplace_back(imu_name_, "linear_acceleration.x", &raw_imu_state_.ax);
    state_interfaces.emplace_back(imu_name_, "linear_acceleration.y", &raw_imu_state_.ay);
    state_interfaces.emplace_back(imu_name_, "linear_acceleration.z", &raw_imu_state_.az);
    state_interfaces.emplace_back(imu_name_, "angular_velocity.x", &raw_imu_state_.gx);
    state_interfaces.emplace_back(imu_name_, "angular_velocity.y", &raw_imu_state_.gy);
    state_interfaces.emplace_back(imu_name_, "angular_velocity.z", &raw_imu_state_.gz);
    state_interfaces.emplace_back(imu_name_, "orientation.x", &raw_imu_state_.qx);
    state_interfaces.emplace_back(imu_name_, "orientation.y", &raw_imu_state_.qy);
    state_interfaces.emplace_back(imu_name_, "orientation.z", &raw_imu_state_.qz);
    state_interfaces.emplace_back(imu_name_, "orientation.w", &raw_imu_state_.qw);
  }

  return state_interfaces;
}









std::vector<hardware_interface::CommandInterface> ViroHardwareInterface::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> command_interfaces;
  
  // Export Velocity Commands
  command_interfaces.emplace_back(left_wheel_name_, hardware_interface::HW_IF_VELOCITY, &cmd_left_vel_);
  command_interfaces.emplace_back(right_wheel_name_, hardware_interface::HW_IF_VELOCITY, &cmd_right_vel_);

  return command_interfaces;
}

hardware_interface::return_type ViroHardwareInterface::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & period)
{
  // 1. Ghost Drive Fallback: Simulate odometry if hardware is disconnected
  if (!connected_) {
    double dt = period.seconds();
    if (dt > 0.0) {
      left_pos_ += cmd_left_vel_ * dt;
      right_pos_ += cmd_right_vel_ * dt;
      left_vel_ = cmd_left_vel_;
      right_vel_ = cmd_right_vel_;
      
      RCLCPP_INFO_THROTTLE(rclcpp::get_logger("ViroHardwareInterface"), steady_clock_, 2000,
        "MOCK MODE ACTIVE: Simulating Odometry | Pos(%.3f, %.3f)", 
        left_pos_, right_pos_);
    }
    return hardware_interface::return_type::OK;
  }

  // 2. CRUD: Fetch raw data from physical serial port
  if (comm_->read_values(raw_wheel_state_, raw_imu_state_)) {
    
    // --- Orchestration: Perform Kinematic Math ---
    // pos = (ticks / ticks_per_rev) * 2 * PI
    double left_pos_new = (static_cast<double>(raw_wheel_state_.left_ticks) / ticks_per_rev_) * 2.0 * M_PI;
    double right_pos_new = (static_cast<double>(raw_wheel_state_.right_ticks) / ticks_per_rev_) * 2.0 * M_PI;

    // RCLCPP_INFO(rclcpp::get_logger("ViroHardwareInterface"), "Ticks: L=%ld R=%ld", raw_wheel_state_.left_ticks, raw_wheel_state_.right_ticks);
    // std::cout << "left_ticks: " << raw_wheel_state_.left_ticks << "   right_ticks: " << raw_wheel_state_.right_ticks << std::endl;

    // 3. Stellar Estimation: Velocity calculation using period
    double dt = period.seconds();
    if (dt > 0.0) {
      left_vel_ = (left_pos_new - left_pos_) / dt;
      right_vel_ = (right_pos_new - right_pos_) / dt;
      
      RCLCPP_INFO(rclcpp::get_logger("ViroHardwareInterface"), 
        "READ: Ticks(%ld, %ld) -> Pos(%.3f, %.3f) -> Vel(%.3f, %.3f)", 
        raw_wheel_state_.left_ticks, raw_wheel_state_.right_ticks, left_pos_new, right_pos_new, left_vel_, right_vel_);
    }
    
    // Update stored positions
    left_pos_ = left_pos_new;
    right_pos_ = right_pos_new;

    // 4. IMU Orchestration & Publishing
    if (has_imu_ && raw_imu_state_.present) {
      sensor_msgs::msg::Imu imu_msg;
      imu_msg.header.stamp = rclcpp::Clock().now();
      imu_msg.header.frame_id = "imu_link";
      
      // Stellar precision: No components lost!
      imu_msg.orientation.x = raw_imu_state_.qx;
      imu_msg.orientation.y = raw_imu_state_.qy;
      imu_msg.orientation.z = raw_imu_state_.qz;
      imu_msg.orientation.w = raw_imu_state_.qw;
      imu_msg.linear_acceleration.x = raw_imu_state_.ax;
      imu_msg.linear_acceleration.y = raw_imu_state_.ay;
      imu_msg.linear_acceleration.z = raw_imu_state_.az;
      imu_msg.angular_velocity.x = raw_imu_state_.gx;
      imu_msg.angular_velocity.y = raw_imu_state_.gy;
      imu_msg.angular_velocity.z = raw_imu_state_.gz;

      imu_pub_->publish(imu_msg);
    }
    
    return hardware_interface::return_type::OK;
  }
  return hardware_interface::return_type::OK;
}










hardware_interface::return_type ViroHardwareInterface::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  // Orchestration: Convert joint velocity (rad/s) to wheel linear velocity (m/s)
  // v = omega * R
  double v_left = cmd_left_vel_ * wheel_radius_;
  double v_right = cmd_right_vel_ * wheel_radius_;

  // CRUD: Pass computed speeds to the data pipe
  if (connected_) {
    if (comm_->write_values(v_left, v_right)) {
      RCLCPP_INFO(rclcpp::get_logger("ViroHardwareInterface"), "WRITE: CmdVel(%.3f, %.3f) -> Linear(%.3f, %.3f)", 
        cmd_left_vel_, cmd_right_vel_, v_left, v_right);
      return hardware_interface::return_type::OK;
    }
  
    return hardware_interface::return_type::ERROR;
  }
  
  return hardware_interface::return_type::OK;
}

}  // namespace viro_hardware

PLUGINLIB_EXPORT_CLASS(viro_hardware::ViroHardwareInterface, hardware_interface::SystemInterface)
