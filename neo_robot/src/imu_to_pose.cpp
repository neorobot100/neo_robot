#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

class ImuToPose : public rclcpp::Node
{
public:
    ImuToPose() : Node("imu_to_pose")
    {
        sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/imu",
            rclcpp::SensorDataQoS(),
            std::bind(&ImuToPose::cb, this, std::placeholders::_1));

        pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(
            "/imu_pose", 10);

        RCLCPP_INFO(get_logger(), "imu_to_pose node started");
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;

    void cb(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        geometry_msgs::msg::PoseStamped pose;
        pose.header = msg->header;

        pose.pose.orientation = msg->orientation;
        pose.pose.position.x = 0.0;
        pose.pose.position.y = 0.0;
        pose.pose.position.z = 0.0;

        pub_->publish(pose);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImuToPose>());
    rclcpp::shutdown();
    return 0;
}
