#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>

class ImuTFBroadcaster : public rclcpp::Node
{
public:
    ImuTFBroadcaster() : Node("imu_tf_broadcaster")
    {
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/imu",
            rclcpp::SensorDataQoS(),
            std::bind(&ImuTFBroadcaster::imu_cb, this, std::placeholders::_1));

        RCLCPP_INFO(get_logger(), "IMU TF broadcaster started");
    }

private:
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    void imu_cb(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        geometry_msgs::msg::TransformStamped tf;

        tf.header.stamp = msg->header.stamp;
        tf.header.frame_id = "map";       // 부모 프레임
        tf.child_frame_id  = "imu_link";  // IMU 프레임

        // 위치는 0 (IMU만 보는 단계)
        tf.transform.translation.x = 0.0;
        tf.transform.translation.y = 0.0;
        tf.transform.translation.z = 0.0;

        // ★ IMU orientation 그대로 사용
        tf.transform.rotation = msg->orientation;

        tf_broadcaster_->sendTransform(tf);
    }
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ImuTFBroadcaster>());
    rclcpp::shutdown();
    return 0;
}
