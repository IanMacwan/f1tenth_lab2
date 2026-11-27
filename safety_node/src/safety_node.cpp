#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "ackermann_msgs/msg/ackermann_drive_stamped.hpp"
#include "std_msgs/msg/float64.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

namespace
{
// Below this closing speed a beam is treated as non-converging (avoids
// divide-by-zero and noise near beams roughly perpendicular to travel).
constexpr double kMinClosingSpeed = 1e-3;

bool is_valid_range(float r, const sensor_msgs::msg::LaserScan & scan)
{
    return std::isfinite(r) && r >= scan.range_min && r <= scan.range_max;
}

double median(std::vector<double> & v)
{
    auto mid = v.begin() + static_cast<std::ptrdiff_t>(v.size() / 2);
    std::nth_element(v.begin(), mid, v.end());
    return *mid;
}
}

class Safety : public rclcpp::Node {
// The class that handles emergency braking

public:
    Safety() : Node("safety_node")
    {
        declare_parameter<double>("ttc_threshold", 1.0);

        declare_parameter<bool>("validation.enable", true);
        declare_parameter<double>("validation.cone_half_angle", 0.52);
        declare_parameter<double>("validation.min_scan_dt", 0.05);
        declare_parameter<double>("validation.max_scan_dt", 0.5);
        declare_parameter<double>("validation.max_odom_age", 0.1);
        declare_parameter<double>("validation.max_yaw_rate", 0.2);
        declare_parameter<double>("validation.max_range_jump", 0.5);
        declare_parameter<int>("validation.min_beams", 20);
        declare_parameter<double>("validation.max_speed_error", 0.5);
        declare_parameter<int>("validation.mismatch_scans", 5);
        declare_parameter<double>("validation.test_odom_scale", 1.0);

        drive_publisher_ = create_publisher<ackermann_msgs::msg::AckermannDriveStamped>(
            "/drive", 10);
        lidar_speed_publisher_ = create_publisher<std_msgs::msg::Float64>(
            "/safety/lidar_speed", 10);
        speed_error_publisher_ = create_publisher<std_msgs::msg::Float64>(
            "/safety/speed_error", 10);

        odom_subscriber_ = create_subscription<nav_msgs::msg::Odometry>(
            "/ego_racecar/odom", 10,
            std::bind(&Safety::odom_callback, this, std::placeholders::_1));

        scan_subscriber_ = create_subscription<sensor_msgs::msg::LaserScan>(
            "/scan", rclcpp::SensorDataQoS(),
            std::bind(&Safety::scan_callback, this, std::placeholders::_1));
    }

private:
    double speed_ = 0.0;
    double yaw_rate_ = 0.0;
    rclcpp::Time last_odom_time_;
    bool have_odom_ = false;

    std::vector<float> prev_ranges_;
    rclcpp::Time prev_scan_time_;
    bool have_prev_scan_ = false;
    int mismatch_count_ = 0;

    rclcpp::Publisher<ackermann_msgs::msg::AckermannDriveStamped>::SharedPtr drive_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr lidar_speed_publisher_;
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr speed_error_publisher_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_subscriber_;
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_subscriber_;

    void odom_callback(const nav_msgs::msg::Odometry::ConstSharedPtr msg)
    {
        speed_ = msg->twist.twist.linear.x;
        yaw_rate_ = msg->twist.twist.angular.z;
        last_odom_time_ = rclcpp::Time(msg->header.stamp);
        have_odom_ = true;
    }

    void store_reference(const sensor_msgs::msg::LaserScan & scan, const rclcpp::Time & t)
    {
        prev_ranges_ = scan.ranges;
        prev_scan_time_ = t;
        have_prev_scan_ = true;
    }

    void validate_lidar(const sensor_msgs::msg::LaserScan & scan)
    {
        const rclcpp::Time t(scan.header.stamp);

        if (!have_prev_scan_ || prev_ranges_.size() != scan.ranges.size()) {
            store_reference(scan, t);
            return;
        }

        const double dt = (t - prev_scan_time_).seconds();
        if (dt <= 0.0 || dt > get_parameter("validation.max_scan_dt").as_double()) {
            store_reference(scan, t);
            return;
        }
        if (dt < get_parameter("validation.min_scan_dt").as_double()) {
            return;
        }

        const std::vector<float> prev = prev_ranges_;
        store_reference(scan, t);

        if (!have_odom_) {
            return;
        }
        const double odom_age = std::abs((t - last_odom_time_).seconds());
        if (odom_age > get_parameter("validation.max_odom_age").as_double()) {
            RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                "Odometry is %.3f s away from scan stamp; skipping LiDAR validation", odom_age);
            return;
        }
        if (std::abs(yaw_rate_) > get_parameter("validation.max_yaw_rate").as_double()) {
            return;
        }

        const double cone = get_parameter("validation.cone_half_angle").as_double();
        const double max_jump = get_parameter("validation.max_range_jump").as_double();

        std::vector<double> estimates;
        estimates.reserve(scan.ranges.size());
        for (size_t i = 0; i < scan.ranges.size(); ++i) {
            const double angle = scan.angle_min +
                static_cast<double>(i) * scan.angle_increment;
            if (std::abs(angle) > cone) {
                continue;
            }
            const float r = scan.ranges[i];
            const float r_prev = prev[i];
            if (!is_valid_range(r, scan) || !is_valid_range(r_prev, scan)) {
                continue;
            }
            const double dr = static_cast<double>(r) - static_cast<double>(r_prev);
            if (std::abs(dr) > max_jump) {
                continue;
            }
            estimates.push_back(-(dr / dt) / std::cos(angle));
        }

        if (static_cast<int>(estimates.size()) <
            get_parameter("validation.min_beams").as_int())
        {
            return;
        }

        const double lidar_speed = median(estimates);
        const double odom_speed = speed_ * get_parameter("validation.test_odom_scale").as_double();
        const double error = lidar_speed - odom_speed;

        std_msgs::msg::Float64 out;
        out.data = lidar_speed;
        lidar_speed_publisher_->publish(out);
        out.data = error;
        speed_error_publisher_->publish(out);

        const int needed = static_cast<int>(get_parameter("validation.mismatch_scans").as_int());
        if (std::abs(error) > get_parameter("validation.max_speed_error").as_double()) {
            ++mismatch_count_;
            if (mismatch_count_ >= needed) {
                RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 1000,
                    "LiDAR/odom mismatch: lidar=%.2f m/s odom=%.2f m/s err=%.2f (%zu beams)",
                    lidar_speed, odom_speed, error, estimates.size());
            }
        } else {
            if (mismatch_count_ >= needed) {
                RCLCPP_INFO(get_logger(), "LiDAR/odom agree again (err=%.2f m/s)", error);
            }
            mismatch_count_ = 0;
        }
    }

    void scan_callback(const sensor_msgs::msg::LaserScan::ConstSharedPtr scan_msg)
    {
        if (get_parameter("validation.enable").as_bool()) {
            validate_lidar(*scan_msg);
        }

        // Only forward motion can close range on beams ahead of the car.
        if (speed_ <= kMinClosingSpeed) {
            return;
        }

        const double ttc_threshold = get_parameter("ttc_threshold").as_double();

        for (size_t i = 0; i < scan_msg->ranges.size(); ++i) {
            const float range = scan_msg->ranges[i];
            if (!is_valid_range(range, *scan_msg)) {
                continue;
            }

            const double angle = scan_msg->angle_min +
                static_cast<double>(i) * scan_msg->angle_increment;
            const double closing_speed = speed_ * std::cos(angle);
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
