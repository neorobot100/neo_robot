#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <cmath>

class DiffOdom : public rclcpp::Node
{
public:
    DiffOdom() : Node("diff_odom")
    {
        odom_pub_ = create_publisher<nav_msgs::msg::Odometry>("/odom", 10);
        tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

        imu_sub_ = create_subscription<sensor_msgs::msg::Imu>(
            "/imu",
            rclcpp::SensorDataQoS(),
            std::bind(&DiffOdom::imu_cb, this, std::placeholders::_1));

        // TODO: 엔코더 토픽 연결 (예: /encoders)
        // encoder_sub_ = ...

        RCLCPP_INFO(get_logger(), "Diff odometry started");
    }

private:
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
    std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

    double x_ = 0.0, y_ = 0.0;
    double yaw_ = 0.0;

    // 예시 파라미터
    const double wheel_radius_ = 0.05;     // 5cm
    const double wheel_base_   = 0.30;     // 30cm
    const int ticks_per_rev_   = 2048;

    int last_left_ = 0;
    int last_right_ = 0;

    void imu_cb(const sensor_msgs::msg::Imu::SharedPtr msg)
    {
        // yaw 추출
        tf2::Quaternion q(
            msg->orientation.x,
            msg->orientation.y,
            msg->orientation.z,
            msg->orientation.w);

        tf2::Matrix3x3 m(q);
        double roll, pitch;
        m.getRPY(roll, pitch, yaw_);
    }

    void update_odom(int left, int right)
    {
        int dl = left - last_left_;
        int dr = right - last_right_;
        last_left_ = left;
        last_right_ = right;

        double dist_l = 2 * M_PI * wheel_radius_ * dl / ticks_per_rev_;
        double dist_r = 2 * M_PI * wheel_radius_ * dr / ticks_per_rev_;

        double ds = (dist_l + dist_r) / 2.0;

        x_ += ds * cos(yaw_);
        y_ += ds * sin(yaw_);

        publish_odom();
    }

    void publish_odom()
    {
        auto now = get_clock()->now();

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = now;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";

        odom.pose.pose.position.x = x_;
        odom.pose.pose.position.y = y_;

        tf2::Quaternion q;
        q.setRPY(0, 0, yaw_);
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
        tf.transform.rotation = odom.pose.pose.orientation;

        tf_broadcaster_->sendTransform(tf);
    }
};
