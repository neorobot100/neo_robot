#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
//

/* 빌드 build
cd ~/ros2_ws
colcon build --packages-select cmdvel_to_serial
source install/setup.bash
*/
//ros2 run cmdvel_to_serial cmdvel_to_serial --ros-args -p port:=/dev/ttyUSB1

/*
터미널 1
ros2 run teleop_twist_keyboard teleop_twist_keyboard

터미널 2
ros2 topic echo /cmd_vel

FW 시리얼 로그에서
V:0.30 W:0.00
V:0.30 W:0.15

*/
class CmdVelToSerial : public rclcpp::Node
{
public:
  CmdVelToSerial() : Node("cmdvel_to_serial")
  {
    // 시리얼 포트 파라미터
    this->declare_parameter<std::string>("port", "/dev/ttyUSB1");
    this->get_parameter("port", port_);

    openSerial();

    sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      std::bind(&CmdVelToSerial::callback, this, std::placeholders::_1)
    );

    RCLCPP_INFO(this->get_logger(), "cmd_vel -> serial bridge started");
  }

private:
  void openSerial()
  {
    fd_ = open(port_.c_str(), O_RDWR | O_NOCTTY | O_SYNC);
    if (fd_ < 0)
    {
      RCLCPP_FATAL(this->get_logger(), "Cannot open serial port");
      rclcpp::shutdown();
    }

    termios tty{};
    tcgetattr(fd_, &tty);
    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    tty.c_cflag &= ~PARENB;
    tty.c_cflag &= ~CSTOPB;
    tcsetattr(fd_, TCSANOW, &tty);
  }

  void callback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    char buf[64];
    int len = snprintf(buf, sizeof(buf),
                       "V:%.2f W:%.2f\n",
                       msg->linear.x,
                       msg->angular.z);
    write(fd_, buf, len);
  }

  std::string port_;
  int fd_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CmdVelToSerial>());
  rclcpp::shutdown();
  return 0;
}
