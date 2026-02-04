#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
#include <string.h>
uint8_t crc8(const uint8_t *data, uint8_t len);
class CmdVelToSerial : public rclcpp::Node
{
public:
    CmdVelToSerial() : Node("cmdvel_to_serial")
    {
        sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            "/cmd_vel", 10,
            std::bind(&CmdVelToSerial::cmdvel_cb, this, std::placeholders::_1));

        open_serial("/dev/ttyUSB0");

        RCLCPP_INFO(this->get_logger(), "cmd_vel → UART node started");
    }

    ~CmdVelToSerial()
    {
        if (fd_ >= 0) close(fd_);
    }

private:
    int fd_{-1};
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr sub_;

    void open_serial(const char *dev)
    {
        fd_ = open(dev, O_RDWR | O_NOCTTY);
        if (fd_ < 0) {
            RCLCPP_ERROR(this->get_logger(), "UART open failed");
            return;
        }

        struct termios tio{};
        tcgetattr(fd_, &tio);

        cfmakeraw(&tio);
        cfsetispeed(&tio, B115200);
        cfsetospeed(&tio, B115200);
        tio.c_cflag |= (CLOCAL | CREAD);

        tcsetattr(fd_, TCSANOW, &tio);
    }

    void cmdvel_cb(const geometry_msgs::msg::Twist::SharedPtr msg)
    {
        float v = msg->linear.x;      // m/s
        float w = msg->angular.z;     // rad/s

        int16_t v_i = (int16_t)(v * 1000.0f);   // mm/s
        int16_t w_i = (int16_t)(w * 1000.0f);   // mrad/s

        uint8_t tx[9];
        uint8_t idx = 0;

        tx[idx++] = 0xAA;
        tx[idx++] = 0x55;
        tx[idx++] = 6;        // LEN
        tx[idx++] = 0x10;     // CMD_VEL

        tx[idx++] = (v_i >> 8) & 0xFF;
        tx[idx++] = v_i & 0xFF;

        tx[idx++] = (w_i >> 8) & 0xFF;
        tx[idx++] = w_i & 0xFF;

        tx[idx] = crc8(tx, idx);   // CRC 계산
        idx++;

        write(fd_, tx, idx);

        RCLCPP_DEBUG(this->get_logger(),
            "TX cmd_vel v=%d w=%d crc=0x%02X", v_i, w_i, tx[idx-1]);
    }

};


uint8_t crc8(const uint8_t *data, uint8_t len)
{
    uint8_t crc = 0x00;

    for (uint8_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (uint8_t b = 0; b < 8; b++) {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0x07;
            else
                crc <<= 1;
        }
    }
    return crc;
}


int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<CmdVelToSerial>());
    rclcpp::shutdown();
    return 0;
}
