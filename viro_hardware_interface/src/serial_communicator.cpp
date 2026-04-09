#include "viro_hardware_interface/serial_communicator.hpp"

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>
#include <cstring>
#include <sstream>
#include <rclcpp/logging.hpp>

namespace viro_hardware
{

SerialCommunicator::SerialCommunicator(const std::string & port, int baud_rate)
: port_(port), baud_rate_(baud_rate)
{
}

SerialCommunicator::~SerialCommunicator()
{
  disconnect();
}

bool SerialCommunicator::connect()
{
  serial_fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
  if (serial_fd_ < 0) {
    return false;
  }

  struct termios tty;
  if (tcgetattr(serial_fd_, &tty) != 0) {
    return false;
  }

  tcflush(serial_fd_, TCIFLUSH);

  // Modern serial config
  cfsetispeed(&tty, B115200);
  cfsetospeed(&tty, B115200);

  tty.c_cflag = (tty.c_cflag & ~CSIZE) | CS8;
  tty.c_iflag &= ~IGNBRK;
  tty.c_lflag = 0;
  tty.c_oflag = 0;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 5;
  tty.c_iflag &= ~(IXON | IXOFF | IXANY);
  tty.c_cflag |= (CLOCAL | CREAD);
  tty.c_cflag &= ~(PARENB | PARODD);
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;

  if (tcsetattr(serial_fd_, TCSANOW, &tty) != 0) {
    return false;
  }

  return true;
}

void SerialCommunicator::disconnect()
{
  if (serial_fd_ != -1) {
    close(serial_fd_);
    serial_fd_ = -1;
  }
}

bool SerialCommunicator::read_values(WheelData & wheel_data, ImuData & imu_data)
{
  if (serial_fd_ < 0) return false;

  char buf[512];
  int n = ::read(serial_fd_, buf, sizeof(buf));

  if (n > 0) {
    serial_buffer_.append(buf, n);

    size_t pos;
    while ((pos = serial_buffer_.find('\n')) != std::string::npos) {
      std::string line = serial_buffer_.substr(0, pos);
      serial_buffer_.erase(0, pos + 1);

      // --- Pure CRUD: Data Access ---
      if (line.rfind("ENC", 0) == 0) {
        std::istringstream ss(line);
        std::string tag;
        ss >> tag >> wheel_data.left_ticks >> wheel_data.right_ticks;
      }

      if (line.rfind("IMU", 0) == 0) {
        std::istringstream ss(line);
        std::string tag;
        ss >> tag >> imu_data.qx >> imu_data.qy >> imu_data.qz >> imu_data.qw >> 
              imu_data.gx >> imu_data.gy >> imu_data.gz >> 
              imu_data.ax >> imu_data.ay >> imu_data.az;
        imu_data.present = true;
      }
    }
    return true;
  }
  return false;
}

bool SerialCommunicator::write_values(double val_1, double val_2)
{
  if (serial_fd_ < 0) return false;

  char cmd_buffer[128];
  // Strictly CRUD: Format and send provided values
  int len = snprintf(cmd_buffer, sizeof(cmd_buffer), "CMD %.3f %.3f\n", val_1, val_2);
  
  if (len > 0) {
    int wrote = ::write(serial_fd_, cmd_buffer, len);
    return (wrote > 0);
  }
  return false;
}

}  // namespace viro_hardware
