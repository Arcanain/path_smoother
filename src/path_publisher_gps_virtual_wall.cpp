#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

using std::placeholders::_1;

class PathPublisher : public rclcpp::Node {
public:
    PathPublisher()
    : Node("path_publisher_gps_virtual_wall") {
        wall_offset_ = this->declare_parameter<double>("wall_offset", 1.0);
        wall_point_spacing_ = this->declare_parameter<double>("wall_point_spacing", 0.10);
        publish_rate_ = this->declare_parameter<double>("publish_rate", 10.0);
        angle_min_ = this->declare_parameter<double>("angle_min", -M_PI);
        angle_max_ = this->declare_parameter<double>("angle_max", M_PI);
        angle_increment_ = this->declare_parameter<double>("angle_increment", M_PI / 720.0);
        range_min_ = this->declare_parameter<double>("range_min", 0.05);
        range_max_ = this->declare_parameter<double>("range_max", 30.0);
        laser_offset_x_ = this->declare_parameter<double>("laser_offset_x", 0.0);
        laser_offset_y_ = this->declare_parameter<double>("laser_offset_y", 0.0);
        laser_offset_yaw_ = this->declare_parameter<double>("laser_offset_yaw", 0.0);
        const auto scan_topic =
            this->declare_parameter<std::string>("scan_topic", "/virtual_wall_scan");
        const auto odom_topic = this->declare_parameter<std::string>("odom_topic", "/odom");
        scan_frame_id_ = this->declare_parameter<std::string>("scan_frame_id", "laser");

        validateParameters();

        path_pub_ = this->create_publisher<nav_msgs::msg::Path>("tgt_path", 10);
        visualize_path_pub_ =
            this->create_publisher<nav_msgs::msg::Path>("visualize_tgt_path", 10);
        virtual_scan_pub_ =
            this->create_publisher<sensor_msgs::msg::LaserScan>(scan_topic, 10);
        odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            odom_topic, 10, std::bind(&PathPublisher::odomCallback, this, _1));

        const char * home = std::getenv("HOME");
        if (home == nullptr) {
            throw std::runtime_error("HOME environment variable is not set");
        }
        const std::string file_path =
            std::string(home) +
            "/ros2_ws/src/path_smoother/path/tsukuba_1004_gnss_01.csv";
        loadPathData(file_path);
        createVirtualWall();

        const auto timer_period = std::chrono::duration<double>(1.0 / publish_rate_);
        timer_ = this->create_wall_timer(
            std::chrono::duration_cast<std::chrono::nanoseconds>(timer_period),
            std::bind(&PathPublisher::onTimer, this));
    }

private:
    struct Point2D {
        double x;
        double y;
    };

    void validateParameters() const {
        if (wall_offset_ < 0.0 || wall_point_spacing_ <= 0.0) {
            throw std::invalid_argument(
                "wall_offset must be non-negative and wall_point_spacing must be positive");
        }
        if (publish_rate_ <= 0.0) {
            throw std::invalid_argument("publish_rate must be positive");
        }
        if (angle_min_ >= angle_max_ || angle_increment_ <= 0.0) {
            throw std::invalid_argument(
                "angle_min must be less than angle_max and angle_increment must be positive");
        }
        if (range_min_ < 0.0 || range_min_ >= range_max_) {
            throw std::invalid_argument("range_min must be non-negative and less than range_max");
        }
    }

    void loadPathData(const std::string & file_path) {
        std::ifstream file(file_path);
        if (!file.is_open()) {
            RCLCPP_ERROR(this->get_logger(), "Failed to open file: %s", file_path.c_str());
            return;
        }

        std::string line;
        std::getline(file, line);  // Skip the header.
        int pose_count = 0;
        while (std::getline(file, line)) {
            std::stringstream ss(line);
            std::string data;
            std::vector<std::string> row_data;
            while (std::getline(ss, data, ',')) {
                row_data.push_back(data);
            }
            if (row_data.size() < 7) {
                RCLCPP_WARN(this->get_logger(), "Skipping malformed CSV row: %s", line.c_str());
                continue;
            }

            geometry_msgs::msg::PoseStamped pose;
            pose.header.frame_id = "map";
            try {
                pose.pose.position.x = std::stod(row_data[0]);
                pose.pose.position.y = std::stod(row_data[1]);
                pose.pose.position.z = std::stod(row_data[2]);
                pose.pose.orientation.x = std::stod(row_data[3]);
                pose.pose.orientation.y = std::stod(row_data[4]);
                pose.pose.orientation.z = std::stod(row_data[5]);
                pose.pose.orientation.w = std::stod(row_data[6]);
            } catch (const std::exception & error) {
                RCLCPP_WARN(
                    this->get_logger(), "Skipping invalid CSV row (%s): %s",
                    error.what(), line.c_str());
                continue;
            }
            path_.poses.push_back(pose);

            pose.pose.position.z = 0.0;
            visualize_path_.poses.push_back(pose);
            ++pose_count;
        }

        path_.header.frame_id = "map";
        visualize_path_.header.frame_id = "map";
        RCLCPP_INFO(this->get_logger(), "Loaded %d poses from the CSV file.", pose_count);
    }

    void createVirtualWall() {
        wall_points_.clear();
        if (path_.poses.size() < 2) {
            RCLCPP_WARN(
                this->get_logger(),
                "At least two path poses are required to create the virtual wall.");
            return;
        }

        for (std::size_t i = 0; i + 1 < path_.poses.size(); ++i) {
            const auto & start = path_.poses[i].pose.position;
            const auto & end = path_.poses[i + 1].pose.position;
            const double dx = end.x - start.x;
            const double dy = end.y - start.y;
            const double segment_length = std::hypot(dx, dy);
            if (segment_length < 1.0e-6) {
                continue;
            }

            // The path order defines the driving direction; (-dy, dx) is its left normal.
            const double left_x = -dy / segment_length;
            const double left_y = dx / segment_length;
            const int steps = std::max(
                1, static_cast<int>(std::ceil(segment_length / wall_point_spacing_)));
            const int last_step = (i + 2 == path_.poses.size()) ? steps : steps - 1;

            for (int step = 0; step <= last_step; ++step) {
                const double ratio = static_cast<double>(step) / steps;
                wall_points_.push_back(Point2D{
                    start.x + ratio * dx + wall_offset_ * left_x,
                    start.y + ratio * dy + wall_offset_ * left_y});
            }
        }

        RCLCPP_INFO(
            this->get_logger(),
            "Created a left-side virtual wall with %zu points (offset: %.2f m).",
            wall_points_.size(), wall_offset_);
    }

    void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        robot_x_ = msg->pose.pose.position.x;
        robot_y_ = msg->pose.pose.position.y;
        const auto & q = msg->pose.pose.orientation;
        robot_yaw_ = std::atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z));
        odom_received_ = true;
    }

    sensor_msgs::msg::LaserScan createVirtualScan(const rclcpp::Time & stamp) const {
        sensor_msgs::msg::LaserScan scan;
        scan.header.stamp = stamp;
        scan.header.frame_id = scan_frame_id_;
        scan.angle_min = static_cast<float>(angle_min_);
        scan.angle_increment = static_cast<float>(angle_increment_);

        const auto beam_count = static_cast<std::size_t>(
            std::floor((angle_max_ - angle_min_) / angle_increment_)) + 1U;
        scan.angle_max = static_cast<float>(
            angle_min_ + static_cast<double>(beam_count - 1U) * angle_increment_);
        scan.scan_time = static_cast<float>(1.0 / publish_rate_);
        scan.time_increment = beam_count > 1U
            ? scan.scan_time / static_cast<float>(beam_count - 1U)
            : 0.0F;
        scan.range_min = static_cast<float>(range_min_);
        scan.range_max = static_cast<float>(range_max_);
        scan.ranges.assign(beam_count, std::numeric_limits<float>::infinity());

        const double robot_cos = std::cos(robot_yaw_);
        const double robot_sin = std::sin(robot_yaw_);
        const double laser_x =
            robot_x_ + robot_cos * laser_offset_x_ - robot_sin * laser_offset_y_;
        const double laser_y =
            robot_y_ + robot_sin * laser_offset_x_ + robot_cos * laser_offset_y_;
        const double laser_yaw = robot_yaw_ + laser_offset_yaw_;
        const double laser_cos = std::cos(laser_yaw);
        const double laser_sin = std::sin(laser_yaw);

        for (const auto & wall_point : wall_points_) {
            const double map_dx = wall_point.x - laser_x;
            const double map_dy = wall_point.y - laser_y;
            const double local_x = laser_cos * map_dx + laser_sin * map_dy;
            const double local_y = -laser_sin * map_dx + laser_cos * map_dy;
            const double range = std::hypot(local_x, local_y);
            if (range < range_min_ || range > range_max_) {
                continue;
            }

            const double angle = std::atan2(local_y, local_x);
            if (angle < angle_min_ || angle > scan.angle_max) {
                continue;
            }

            const auto index = static_cast<std::size_t>(std::llround(
                (angle - angle_min_) / angle_increment_));
            if (index >= scan.ranges.size()) {
                continue;
            }

            auto & current_range = scan.ranges[index];
            if (!std::isfinite(current_range) || range < current_range) {
                current_range = static_cast<float>(range);
            }
        }
        return scan;
    }

    void onTimer() {
        const auto stamp = this->now();
        path_.header.stamp = stamp;
        visualize_path_.header.stamp = stamp;
        path_pub_->publish(path_);
        visualize_path_pub_->publish(visualize_path_);

        if (!odom_received_) {
            RCLCPP_WARN_THROTTLE(
                this->get_logger(), *this->get_clock(), 5000,
                "Waiting for odometry; virtual wall scan is not published yet.");
            return;
        }
        virtual_scan_pub_->publish(createVirtualScan(stamp));
    }

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr visualize_path_pub_;
    rclcpp::Publisher<sensor_msgs::msg::LaserScan>::SharedPtr virtual_scan_pub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::TimerBase::SharedPtr timer_;
    nav_msgs::msg::Path path_;
    nav_msgs::msg::Path visualize_path_;
    std::vector<Point2D> wall_points_;
    std::string scan_frame_id_;
    double wall_offset_;
    double wall_point_spacing_;
    double publish_rate_;
    double angle_min_;
    double angle_max_;
    double angle_increment_;
    double range_min_;
    double range_max_;
    double laser_offset_x_;
    double laser_offset_y_;
    double laser_offset_yaw_;
    double robot_x_{0.0};
    double robot_y_{0.0};
    double robot_yaw_{0.0};
    bool odom_received_{false};
};

int main(int argc, char * argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<PathPublisher>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}
