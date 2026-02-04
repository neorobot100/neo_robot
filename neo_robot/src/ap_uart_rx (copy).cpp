#include <rclcpp/rclcpp.hpp>

#include <sensor_msgs/msg/imu.hpp>
#include <tf2/LinearMath/Quaternion.h>

#include <termios.h>
#include <fcntl.h>
#include <unistd.h>
#include <errno.h>
#include <string.h>
#include <sys/select.h>

#include <vector>

/* ================= CRC8 ================= */
static uint8_t crc8(const uint8_t *data, size_t len)
{
    uint8_t crc = 0x00;
    for (size_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int b = 0; b < 8; b++) {
            if (crc & 0x80)
                crc = (crc << 1) ^ 0x07;
            else
                crc <<= 1;
        }
    }
    return crc;
}

class APUartRx : public rclcpp::Node
{
public:
    APUartRx() : Node("ap_uart_rx")
    {
        imu_pub_ = this->create_publisher<sensor_msgs::msg::Imu>(
            "/imu", rclcpp::SensorDataQoS());

        open_serial("/dev/ttyUSB0", 115200);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(5),
            std::bind(&APUartRx::read_serial, this));

        RCLCPP_INFO(this->get_logger(),
            "UART RX + protocol + IMU publisher started");
    }

    ~APUartRx()
    {
        if (fd_ >= 0)
            close(fd_);
    }

private:
    int fd_{-1};
    std::vector<uint8_t> rx_buf_;
    rclcpp::TimerBase::SharedPtr timer_;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;

    /* ---------- Serial ---------- */
    void open_serial(const char *dev, int baud)
    {
        (void)baud;

        fd_ = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
        if (fd_ < 0) {
            RCLCPP_ERROR(this->get_logger(),
                         "Failed to open %s : %s",
                         dev, strerror(errno));
            return;
        }

        struct termios tio{};
        tcgetattr(fd_, &tio);

        cfmakeraw(&tio);
        cfsetispeed(&tio, B115200);
        cfsetospeed(&tio, B115200);

        tio.c_cflag |= (CLOCAL | CREAD);
        tio.c_cflag &= ~CRTSCTS;

        tcsetattr(fd_, TCSANOW, &tio);

        tcflush(fd_, TCIOFLUSH);
        rx_buf_.clear();

        RCLCPP_INFO(this->get_logger(),
            "Serial opened (nonblock raw): %s", dev);
    }

    /* ---------- UART Read ---------- */
    void read_serial()
    {
        fd_set rfds;
        struct timeval tv;

        FD_ZERO(&rfds);
        FD_SET(fd_, &rfds);

        tv.tv_sec  = 0;
        tv.tv_usec = 0;

        int ret = select(fd_ + 1, &rfds, NULL, NULL, &tv);
        if (ret <= 0)
            return;

        if (FD_ISSET(fd_, &rfds)) {
            uint8_t buf[256];
            int n = read(fd_, buf, sizeof(buf));
            if (n > 0) {
                rx_buf_.insert(rx_buf_.end(), buf, buf + n);
                parse_rx();
            }
        }
    }

    /* ---------- Parser ---------- */
    void parse_rx()
    {
        while (rx_buf_.size() >= 4) {
            if (rx_buf_[0] != 0xAA || rx_buf_[1] != 0x55) {
                rx_buf_.erase(rx_buf_.begin());
                continue;
            }

            uint8_t len = rx_buf_[2];
            size_t frame_len = 3 + len;

            if (rx_buf_.size() < frame_len)
                return;

            uint8_t crc_rx  = rx_buf_[frame_len - 1];
            uint8_t crc_cal = crc8(rx_buf_.data(), frame_len - 1);

            if (crc_rx == crc_cal) {
                
                handle_packet(rx_buf_.data());
            }

            rx_buf_.erase(rx_buf_.begin(),
                          rx_buf_.begin() + frame_len);
        }
    }

    /* ---------- Packet ---------- */
   void handle_packet(const uint8_t *pkt)
{
    // 디버그 로그 (이미 확인됨)
    RCLCPP_INFO(this->get_logger(), "handle_packet called");

    // ★ 조건 제거, 무조건 IMU publish
    publish_imu(pkt);
}


    /* ---------- IMU Publish ---------- */
    void publish_imu(const uint8_t *pkt)
    {
        int idx = 4;

        idx += 4;               // skip encoders
        idx += 1;               // imu index

        int16_t angle = (pkt[idx] << 8) | pkt[idx+1]; idx += 2;
        int16_t rate  = (pkt[idx] << 8) | pkt[idx+1]; idx += 2;

        int16_t xacc  = (pkt[idx] << 8) | pkt[idx+1]; idx += 2;
        int16_t yacc  = (pkt[idx] << 8) | pkt[idx+1]; idx += 2;
        int16_t zacc  = (pkt[idx] << 8) | pkt[idx+1]; idx += 2;

        sensor_msgs::msg::Imu imu;
        imu.header.stamp = this->now();
        imu.header.frame_id = "imu_link";

        /* yaw만 사용 (rad 변환 필요 시 여기서) */
        //double yaw = ((angle * -0.001)* M_PI) / 180.0;   // 예: raw → rad (튜닝 포인트)
        double yaw = (angle / -100.0) * M_PI / 180.0;
 

while (yaw > M_PI)  yaw -= 2*M_PI;
while (yaw < -M_PI) yaw += 2*M_PI;


        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, yaw);

        imu.orientation.x = q.x();
        imu.orientation.y = q.y();
        imu.orientation.z = q.z();
        imu.orientation.w = q.w();

        imu.angular_velocity.z = rate * 0.001;
        imu.linear_acceleration.x = xacc * 0.001;
        imu.linear_acceleration.y = yacc * 0.001;
        imu.linear_acceleration.z = zacc * 0.001;

        imu_pub_->publish(imu);
        RCLCPP_INFO(this->get_logger(), "publish_imu() called");
    }
};

/* ---------- main ---------- */
int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<APUartRx>());
    rclcpp::shutdown();
    return 0;
}
