#include "rclcpp/rclcpp.hpp"
/// CHECK: include needed ROS msg type headers and libraries
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"

#include <cmath>

namespace
{
// Below this closing speed a beam is treated as non-converging (avoids
// divide-by-zero and noise near beams roughly perpendicular to travel).
constexpr double kMinClosingSpeed = 1e-3;
}

class Safety : public rclcpp::Node {
// The class that handles emergency braking

public:
    Safety() : Node("safety_node")
    {
        /*
        You should also subscribe to the /scan topic to get the
        sensor_msgs/LaserScan messages and the /ego_racecar/odom topic to get
        the nav_msgs/Odometry messages

        The subscribers should use the provided odom_callback and
        scan_callback as callback methods

        NOTE that the x component of the linear velocity in odom is the speed
        */

        declare_parameter<double>("ttc_threshold", 1.0);

        drive_publisher_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
            "/drive", 10);

        odom_subscriber_ = create_subscription<nav_msgs::msg::Odometry>(
            "/ego_racecar/odom", 10,
            std::bind(&Safety::drive_callback, this, std::placeholders::_1));

        scan_subscriber_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", rclcpp::SensorDataQoS(),
            std::bind(&Safety::scan_callback, this, std::placeholders::_1));
    }

private:
    double speed = 0.0;

    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_publisher_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscriber_;

    void drive_callback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        speed = msg->twist.twist.linear.x;
    }

    void scan_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg)
    {
        // Only forward motion can close range on beams ahead of the car.
        if (speed <= kMinClosingSpeed) {
            return;
        }

        const double ttc_threshold = get_parameter("ttc_threshold").as_double();

        for (size_t i = 0; i < scan_msg->ranges.size(); ++i) {
            const float range = scan_msg->ranges[i];
            if (!std::isfinite(range) ||
                range < scan_msg->range_min ||
                range > scan_msg->range_max)
            {
                continue;
            }

            const double angle = scan_msg->angle_min +
                static_cast<double>(i) * scan_msg->angle_increment;
            const double closing_speed = speed * std::cos(angle);
            if (closing_speed <= kMinClosingSpeed) {
                continue;
            }

            const double ttc = static_cast<double>(range) / closing_speed;
            if (ttc < ttc_threshold) {
                ackermann_msgs::msg::AckermannDriveStamped brake_msg;
                brake_msg.drive.speed = 0.0;
                drive_publisher_->publish(brake_msg);
                return;
            }
        }
    }
};

int main(int argc, char ** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<Safety>());
    rclcpp::shutdown();
    return 0;
}
