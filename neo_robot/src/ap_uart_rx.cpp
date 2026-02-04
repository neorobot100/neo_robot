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


#include <nav_msgs/msg/odometry.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <cmath>

/* ================= CRC8 ================= */
uint16_t L_ENC = 0,R_ENC=0;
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

        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>(
            "/odom", 10);

        tf_broadcaster_ =
            std::make_shared<tf2_ros::TransformBroadcaster>(this);

        open_serial("/dev/ttyUSB0", 115200);

        timer_ = this->create_wall_timer( //UART 수신용
            std::chrono::milliseconds(5),
            std::bind(&APUartRx::read_serial, this));

        odom_timer_ = this->create_wall_timer(
            std::chrono::milliseconds(50),   // 20Hz (RViz/TF에 충분) // ✔ ODOM + TF 출력용 (publish_odom)
            std::bind(&APUartRx::publish_odom, this));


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

    rclcpp::TimerBase::SharedPtr odom_timer_;

    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
    
        /* ---------- Odometry ---------- */
    void update_odom(int16_t left, int16_t right);
    void publish_odom();

    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    int16_t last_left_  = 0;
    int16_t last_right_ = 0;

    double x_ = 0.0;
    double y_ = 0.0;
    double yaw_ = 0.0;

    /* 로봇 파라미터 (HW 기준) */
    const double wheel_radius_ = 0.034;        // m  (6.8cm / 2)
    const double wheel_base_   = 0.252;        // m  (바퀴 간 거리)
    const double ticks_per_rev_ = 16.0 * 55.11; // ≈ 881.76     Gear :55.11
    /*
    바퀴 1회전당 엔코더 tick
    ticks_per_wheel_rev = Enc_resolution × Gear
                        = 16 × 55.11
                        = 881.76 ticks
    */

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
    // RCLCPP_INFO(this->get_logger(), "handle_packet called");
        // LEFT / RIGHT encoder (uint16_t 가정)
        int16_t left  = (pkt[4] << 8) | pkt[5];
        int16_t right = (pkt[6] << 8) | pkt[7];
        
        update_odom(left, right);   // ★ 추가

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

        yaw_ = yaw;

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, yaw);

        imu.orientation.x = q.x();
        imu.orientation.y = q.y();
        imu.orientation.z = q.z();
        imu.orientation.w = q.w();

                
        /* ⭐ 여기 추가 ⭐ */
        imu.orientation_covariance[0] = 1e6;   // roll 신뢰 안 함
        imu.orientation_covariance[4] = 1e6;   // pitch 신뢰 안 함
        imu.orientation_covariance[8] = 0.05;  // yaw 신뢰도 (튜닝 포인트)

        imu.angular_velocity.z = rate * 0.001;
        imu.linear_acceleration.x = xacc * 0.001;
        imu.linear_acceleration.y = yacc * 0.001;
        imu.linear_acceleration.z = zacc * 0.001;

        imu_pub_->publish(imu);
       // RCLCPP_INFO(this->get_logger(), "publish_imu() called");
    }

    

};

    void APUartRx::update_odom(int16_t left, int16_t right)
    {
        // 엔코더 변화량
        int32_t dL = left  - last_left_;
        int32_t dR = right - last_right_;

        last_left_  = left;
        last_right_ = right;

        // tick → meter
        double dl = -(double)dL / ticks_per_rev_
                * (2.0 * M_PI * wheel_radius_);
        double dr = (double)dR / ticks_per_rev_
                * (2.0 * M_PI * wheel_radius_);

        // 전진 거리
        double ds = 0.5 * (dl + dr);

        // IMU yaw 사용 (권장)
        x_ += ds * std::cos(yaw_);
        y_ += ds * std::sin(yaw_);

      //  publish_odom();
    }


    void APUartRx::publish_odom()
    {   
        auto now = this->now();

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = now;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";

        odom.pose.pose.position.x = x_;
        odom.pose.pose.position.y = y_;

        tf2::Quaternion q;
        q.setRPY(0.0, 0.0, yaw_);

        odom.pose.pose.orientation.x = q.x();
        odom.pose.pose.orientation.y = q.y();
        odom.pose.pose.orientation.z = q.z();
        odom.pose.pose.orientation.w = q.w();

        odom_pub_->publish(odom);

        geometry_msgs::msg::TransformStamped tf;
        tf.header = odom.header;
        tf.child_frame_id = "base_link";
        tf.transform.translation.x = x_;
        tf.transform.translation.y = y_;
        tf.transform.translation.z = 0.0;
        tf.transform.rotation = odom.pose.pose.orientation;

        tf_broadcaster_->sendTransform(tf);
        // RCLCPP_INFO(this->get_logger(), "publish_odom() called");
        RCLCPP_INFO(this->get_logger(),
            "ODOM x=%.3f y=%.3f yaw=%.3f ",
            x_, y_, yaw_);

    }

/* ---------- main ---------- */
int main(int argc, char *argv[])
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<APUartRx>());
    rclcpp::shutdown();
    return 0;
}
