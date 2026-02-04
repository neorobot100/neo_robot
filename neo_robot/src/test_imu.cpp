#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

class TestImu : public rclcpp::Node
{
public:
    TestImu() : Node("test_imu")
    {
        pub_ = this->create_publisher<sensor_msgs::msg::Imu>("/imu", 10);

        timer_ = this->create_wall_timer(
            std::chrono::milliseconds(100),
            std::bind(&TestImu::tick, this));
    }

private:
    rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr pub_;
    rclcpp::TimerBase::SharedPtr timer_;

    void tick()
    {
        sensor_msgs::msg::Imu imu;
        imu.header.stamp = now();
        imu.header.frame_id = "imu_link";

        // 가짜 데이터
        imu.orientation.w = 1.0;
        imu.angular_velocity.z = 0.1;
        imu.linear_acceleration.x = 0.5;

        pub_->publish(imu);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<TestImu>());
    rclcpp::shutdown();
}
/* 출력
orientation:
  x: 0.0
  y: 0.0
  z: 0.0
  w: 1.0
angular_velocity:
  z: 0.1
linear_acceleration:
  x: 0.5
*/