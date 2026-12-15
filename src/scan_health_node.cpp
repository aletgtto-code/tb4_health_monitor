#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

class ScanHealthNode : public rclcpp::Node
{
public:
  ScanHealthNode()
  : Node("scan_health_node"), updater_(this, 1.0)
  {
    // 1. 声明可配置参数（把第 1 周的审计结论全部参数化）
    scan_topic_ = this->declare_parameter<std::string>("scan_topic", "/scan");
    timeout_sec_ = this->declare_parameter<double>("timeout_sec", 1.0);
    saturated_ratio_error_ = this->declare_parameter<double>("saturated_ratio_error", 0.80);
    front_center_angle_deg_ = this->declare_parameter<double>("front_center_angle_deg", -90.0);
    front_half_angle_deg_ = this->declare_parameter<double>("front_half_angle_deg", 15.0);
    front_warn_distance_m_ = this->declare_parameter<double>("front_warn_distance_m", 0.50);

    // 2. 配置标准诊断发布器（发布到 /diagnostics）
    updater_.setHardwareID("TurtleBot4_Sim");
    updater_.add("lidar_scan_health", this, &ScanHealthNode::produceDiagnostics);

    // 3. 使用 SensorDataQoS (BEST_EFFORT + VOLATILE)，兼容仿真与真机驱动
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_,
      rclcpp::SensorDataQoS(),
      std::bind(&ScanHealthNode::scanCallback, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "ScanHealthNode started: topic=%s, timeout=%.2fs, front_center=%.1f deg",
      scan_topic_.c_str(), timeout_sec_, front_center_angle_deg_);
  }

private:
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    const rclcpp::Time now = this->now();
    last_rx_time_ = now;
    has_received_ = true;

    // 计算消息时间戳滞后（依赖 use_sim_time 对齐时钟）
    const rclcpp::Time msg_stamp(msg->header.stamp, this->get_clock()->get_clock_type());
    last_stamp_delay_sec_ = (now - msg_stamp).seconds();

    constexpr double kPi = 3.14159265358979323846;
    const double center_rad = front_center_angle_deg_ * kPi / 180.0;
    const double half_rad = front_half_angle_deg_ * kPi / 180.0;

    std::size_t valid_count = 0;
    std::size_t at_min_count = 0;
    double front_min = std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < msg->ranges.size(); ++i) {
      const float d = msg->ranges[i];
      if (!std::isfinite(d)) {
        continue;
      }
      if (d >= msg->range_min && d <= msg->range_max) {
        ++valid_count;
        if (std::fabs(d - msg->range_min) < 1e-4f) {
          ++at_min_count;
        }
        const double angle =
          static_cast<double>(msg->angle_min) +
          static_cast<double>(i) * static_cast<double>(msg->angle_increment);
        const double diff = std::fabs(std::atan2(std::sin(angle - center_rad), std::cos(angle - center_rad)));
        if (diff <= half_rad && static_cast<double>(d) < front_min) {
          front_min = static_cast<double>(d);
        }
      }
    }

    total_beams_ = msg->ranges.size();
    valid_beams_ = valid_count;
    at_range_min_beams_ = at_min_count;
    saturated_ratio_ = (total_beams_ > 0)
      ? static_cast<double>(at_range_min_beams_) / static_cast<double>(total_beams_)
      : 1.0;
    front_min_dist_m_ = front_min;
  }

  void produceDiagnostics(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    using DS = diagnostic_msgs::msg::DiagnosticStatus;

    if (!has_received_) {
      stat.summary(DS::STALE, "No LaserScan received yet");
      return;
    }

    const double age_sec = (this->now() - last_rx_time_).seconds();

    // 按严重程度从高到低判定状态
    if (age_sec < 0.0) {
      stat.summary(DS::WARN, "ROS clock jumped backwards");
    } else if (age_sec > timeout_sec_) {
      stat.summary(DS::ERROR, "LaserScan stream timeout");
    } else if (saturated_ratio_ >= saturated_ratio_error_) {
      stat.summary(DS::ERROR, "LaserScan saturated at range_min (suspected stuck sensor)");
    } else if (std::isfinite(front_min_dist_m_) && front_min_dist_m_ < front_warn_distance_m_) {
      stat.summary(DS::WARN, "Front obstacle closer than warning threshold");
    } else {
      stat.summary(DS::OK, "LaserScan healthy");
    }

    // 附带可观测诊断指标（方便上位机和日志排障）
    stat.addf("age_sec", "%.3f", age_sec);
    stat.addf("stamp_delay_sec", "%.3f", last_stamp_delay_sec_);
    stat.add("total_beams", total_beams_);
    stat.add("valid_beams", valid_beams_);
    stat.add("at_range_min_beams", at_range_min_beams_);
    stat.addf("saturated_ratio", "%.3f", saturated_ratio_);
    if (std::isfinite(front_min_dist_m_)) {
      stat.addf("front_min_dist_m", "%.3f", front_min_dist_m_);
    } else {
      stat.add("front_min_dist_m", "inf");
    }
  }

  std::string scan_topic_;
  double timeout_sec_{1.0};
  double saturated_ratio_error_{0.80};
  double front_center_angle_deg_{-90.0};
  double front_half_angle_deg_{15.0};
  double front_warn_distance_m_{0.50};

  bool has_received_{false};
  rclcpp::Time last_rx_time_{0, 0, RCL_ROS_TIME};
  double last_stamp_delay_sec_{0.0};
  std::size_t total_beams_{0};
  std::size_t valid_beams_{0};
  std::size_t at_range_min_beams_{0};
  double saturated_ratio_{0.0};
  double front_min_dist_m_{std::numeric_limits<double>::infinity()};

  diagnostic_updater::Updater updater_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ScanHealthNode>());
  rclcpp::shutdown();
  return 0;
}
