#include <deque>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <memory>
#include <sstream>
#include <string>

#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_updater/diagnostic_updater.hpp"
#include "irobot_create_msgs/msg/hazard_detection.hpp"
#include "irobot_create_msgs/msg/hazard_detection_vector.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/battery_state.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "std_msgs/msg/header.hpp"

class Tb4HealthNode : public rclcpp::Node
{
public:
  Tb4HealthNode()
  : Node("tb4_health_node"), updater_(this, 1.0)
  {
    // 1. 声明全部可配置参数（由 monitor_params.yaml 注入）
    scan_topic_ = this->declare_parameter<std::string>("scan.topic", "/scan");
    scan_timeout_sec_ = this->declare_parameter<double>("scan.timeout_sec", 1.0);
    scan_stamp_delay_warn_sec_ = this->declare_parameter<double>("scan.stamp_delay_warn_sec", 0.5);
    saturated_ratio_error_ = this->declare_parameter<double>("scan.saturated_ratio_error", 0.80);
    front_center_angle_deg_ = this->declare_parameter<double>("scan.front_center_angle_deg", -90.0);
    front_half_angle_deg_ = this->declare_parameter<double>("scan.front_half_angle_deg", 15.0);
    front_warn_distance_m_ = this->declare_parameter<double>("scan.front_warn_distance_m", 0.50);
    scan_min_rate_hz_ = this->declare_parameter<double>("scan.min_rate_hz", 25.0);
    rate_window_sec_ = this->declare_parameter<double>("rate_window_sec", 1.0);

    odom_topic_ = this->declare_parameter<std::string>("odom.topic", "/odom");
    odom_timeout_sec_ = this->declare_parameter<double>("odom.timeout_sec", 1.0);
    odom_stamp_delay_warn_sec_ = this->declare_parameter<double>("odom.stamp_delay_warn_sec", 0.5);
    max_linear_speed_mps_ = this->declare_parameter<double>("odom.max_linear_speed_mps", 2.0);
    max_angular_speed_rps_ = this->declare_parameter<double>("odom.max_angular_speed_rps", 4.0);
    odom_min_rate_hz_ = this->declare_parameter<double>("odom.min_rate_hz", 25.0);

    battery_topic_ = this->declare_parameter<std::string>("battery.topic", "/battery_state");
    battery_timeout_sec_ = this->declare_parameter<double>("battery.timeout_sec", 20.0);
    battery_stamp_delay_warn_sec_ = this->declare_parameter<double>("battery.stamp_delay_warn_sec", 1.0);
    battery_warn_pct_ = this->declare_parameter<double>("battery.warn_percentage", 0.20);
    battery_error_pct_ = this->declare_parameter<double>("battery.error_percentage", 0.05);
    battery_warn_volt_ = this->declare_parameter<double>("battery.warn_voltage", 15.0);
    battery_error_volt_ = this->declare_parameter<double>("battery.error_voltage", 13.0);

    hazard_topic_ = this->declare_parameter<std::string>("hazard.topic", "/hazard_detection");
    hazard_timeout_sec_ = this->declare_parameter<double>("hazard.timeout_sec", 1.0);
    hazard_stamp_delay_warn_sec_ = this->declare_parameter<double>("hazard.stamp_delay_warn_sec", 0.5);

    // 2. 注册 4 路标准诊断项（名称与 aggregator.yaml 的 contains 对应）
    updater_.setHardwareID("TurtleBot4_Sim");
    updater_.add("Lidar Scan", this, &Tb4HealthNode::diagScan);
    updater_.add("Odometry", this, &Tb4HealthNode::diagOdom);
    updater_.add("Battery", this, &Tb4HealthNode::diagBattery);
    updater_.add("Safety Hazards", this, &Tb4HealthNode::diagHazard);

    // 3. 统一使用 SensorDataQoS 订阅
    const auto qos = rclcpp::SensorDataQoS();
    scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>(
      scan_topic_, qos, std::bind(&Tb4HealthNode::onScan, this, std::placeholders::_1));
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
      odom_topic_, qos, std::bind(&Tb4HealthNode::onOdom, this, std::placeholders::_1));
    battery_sub_ = this->create_subscription<sensor_msgs::msg::BatteryState>(
      battery_topic_, qos, std::bind(&Tb4HealthNode::onBattery, this, std::placeholders::_1));
    hazard_sub_ = this->create_subscription<irobot_create_msgs::msg::HazardDetectionVector>(
      hazard_topic_, qos, std::bind(&Tb4HealthNode::onHazard, this, std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "Tb4HealthNode started (scan=%.1fs, odom=%.1fs, battery=%.1fs, hazard=%.1fs)",
      scan_timeout_sec_, odom_timeout_sec_, battery_timeout_sec_, hazard_timeout_sec_);
  }

private:
  struct ChannelTiming
  {
    bool has_received{false};
    rclcpp::Time first_rx_time{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_rx_time{0, 0, RCL_ROS_TIME};
    double last_stamp_delay_sec{0.0};
    double last_rate_hz{0.0};
    std::deque<rclcpp::Time> rx_window;
  };

  void recordTiming(ChannelTiming & t, const std_msgs::msg::Header & header)
  {
    const rclcpp::Time now = this->now();
    if (!t.has_received) {
      t.first_rx_time = now;
      t.has_received = true;
    }
    if (!t.rx_window.empty() && now < t.rx_window.back()) {
      t.rx_window.clear();
      t.first_rx_time = now;
    }
    t.last_rx_time = now;
    t.rx_window.push_back(now);
    while (!t.rx_window.empty() && (now - t.rx_window.front()).seconds() > rate_window_sec_) {
      t.rx_window.pop_front();
    }
    const rclcpp::Time msg_stamp(header.stamp, this->get_clock()->get_clock_type());
    t.last_stamp_delay_sec = (now - msg_stamp).seconds();
  }

  // 共用时间健康检查：未收到首帧(STALE)、时钟倒退(WARN)、断流超时(ERROR) + 仿真时钟滑动窗口频率
  bool checkBasicTiming(
    diagnostic_updater::DiagnosticStatusWrapper & stat,
    ChannelTiming & t,
    double timeout_sec,
    const std::string & label)
  {
    using DS = diagnostic_msgs::msg::DiagnosticStatus;
    if (!t.has_received) {
      stat.summary(DS::STALE, label + ": waiting for first message");
      return false;
    }
    const rclcpp::Time now = this->now();
    const double age_sec = (now - t.last_rx_time).seconds();
    while (!t.rx_window.empty() && (now - t.rx_window.front()).seconds() > rate_window_sec_) {
      t.rx_window.pop_front();
    }
    const double elapsed = (now - t.first_rx_time).seconds();
    const double denom = std::min(std::max(elapsed, 0.1), rate_window_sec_);
    t.last_rate_hz = static_cast<double>(t.rx_window.size()) / denom;

    stat.addf("age_sec", "%.3f", age_sec);
    stat.addf("stamp_delay_sec", "%.3f", t.last_stamp_delay_sec);
    stat.addf("rate_hz", "%.2f", t.last_rate_hz);

    if (age_sec < 0.0) {
      stat.summary(DS::WARN, label + ": ROS clock jumped backwards");
      return false;
    }
    if (age_sec > timeout_sec) {
      stat.summary(DS::ERROR, label + ": stream timeout");
      return false;
    }
    return true;
  }

  static std::string hazardTypeToString(uint8_t type)
  {
    using HD = irobot_create_msgs::msg::HazardDetection;
    switch (type) {
      case HD::BACKUP_LIMIT:     return "BACKUP_LIMIT";
      case HD::BUMP:             return "BUMP";
      case HD::CLIFF:            return "CLIFF";
      case HD::STALL:            return "STALL";
      case HD::WHEEL_DROP:       return "WHEEL_DROP";
      case HD::OBJECT_PROXIMITY: return "OBJECT_PROXIMITY";
      default:                   return "UNKNOWN(" + std::to_string(type) + ")";
    }
  }

  // ---------------- 4 路回调函数 ----------------
  void onScan(const sensor_msgs::msg::LaserScan::SharedPtr msg)
  {
    recordTiming(scan_timing_, msg->header);

    constexpr double kPi = 3.14159265358979323846;
    const double center_rad = front_center_angle_deg_ * kPi / 180.0;
    const double half_rad = front_half_angle_deg_ * kPi / 180.0;

    std::size_t valid = 0;
    std::size_t at_min = 0;
    double front_min = std::numeric_limits<double>::infinity();

    for (std::size_t i = 0; i < msg->ranges.size(); ++i) {
      const float d = msg->ranges[i];
      if (!std::isfinite(d) || d < msg->range_min || d > msg->range_max) {
        continue;
      }
      ++valid;
      if (std::fabs(d - msg->range_min) < 1e-4f) {
        ++at_min;
      }
      const double angle =
        static_cast<double>(msg->angle_min) +
        static_cast<double>(i) * static_cast<double>(msg->angle_increment);
      const double diff = std::fabs(std::atan2(std::sin(angle - center_rad), std::cos(angle - center_rad)));
      if (diff <= half_rad && static_cast<double>(d) < front_min) {
        front_min = static_cast<double>(d);
      }
    }

    scan_total_beams_ = msg->ranges.size();
    scan_valid_beams_ = valid;
    scan_at_min_beams_ = at_min;
    scan_saturated_ratio_ = (scan_total_beams_ > 0)
      ? static_cast<double>(at_min) / static_cast<double>(scan_total_beams_)
      : 1.0;
    scan_front_min_m_ = front_min;
  }

  void onOdom(const nav_msgs::msg::Odometry::SharedPtr msg)
  {
    recordTiming(odom_timing_, msg->header);

    const auto & p = msg->pose.pose.position;
    const auto & q = msg->pose.pose.orientation;
    const auto & v = msg->twist.twist.linear;
    const auto & w = msg->twist.twist.angular;

    odom_has_nan_ = !(
      std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
      std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) && std::isfinite(q.w) &&
      std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z) &&
      std::isfinite(w.x) && std::isfinite(w.y) && std::isfinite(w.z));

    odom_x_ = p.x;
    odom_y_ = p.y;
    odom_linear_speed_ = std::hypot(v.x, v.y);
    odom_angular_z_ = w.z;
  }

  void onBattery(const sensor_msgs::msg::BatteryState::SharedPtr msg)
  {
    recordTiming(battery_timing_, msg->header);
    battery_has_nan_ = !(std::isfinite(msg->percentage) && std::isfinite(msg->voltage));
    battery_pct_ = msg->percentage;
    battery_volt_ = msg->voltage;
  }

  void onHazard(const irobot_create_msgs::msg::HazardDetectionVector::SharedPtr msg)
  {
    recordTiming(hazard_timing_, msg->header);
    using HD = irobot_create_msgs::msg::HazardDetection;

    hazard_count_ = msg->detections.size();
    hazard_has_severe_ = false;
    std::ostringstream oss;
    for (std::size_t i = 0; i < msg->detections.size(); ++i) {
      const uint8_t t = msg->detections[i].type;
      if (t == HD::CLIFF || t == HD::WHEEL_DROP || t == HD::STALL) {
        hazard_has_severe_ = true;
      }
      if (i > 0) {
        oss << ", ";
      }
      oss << hazardTypeToString(t);
    }
    hazard_summary_ = (hazard_count_ > 0) ? oss.str() : "NONE";
  }

  // ---------------- 4 路诊断判定 ----------------
  void diagScan(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    using DS = diagnostic_msgs::msg::DiagnosticStatus;
    if (!checkBasicTiming(stat, scan_timing_, scan_timeout_sec_, "Lidar")) {
      return;
    }

    const double scan_elapsed = (this->now() - scan_timing_.first_rx_time).seconds();
    if (scan_saturated_ratio_ >= saturated_ratio_error_) {
      stat.summary(DS::ERROR, "LaserScan saturated at range_min (suspected stuck sensor)");
    } else if (scan_timing_.last_stamp_delay_sec > scan_stamp_delay_warn_sec_) {
      stat.summary(DS::WARN, "LaserScan timestamp delay high");
    } else if (scan_min_rate_hz_ > 0.0 && scan_elapsed >= 0.5 &&
               scan_timing_.last_rate_hz < scan_min_rate_hz_) {
      stat.summary(DS::WARN, "LaserScan frequency low (suspected packet drop)");
    } else if (std::isfinite(scan_front_min_m_) && scan_front_min_m_ < front_warn_distance_m_) {
      stat.summary(DS::WARN, "Front obstacle closer than warning threshold");
    } else {
      stat.summary(DS::OK, "LaserScan healthy");
    }

    stat.add("total_beams", scan_total_beams_);
    stat.add("valid_beams", scan_valid_beams_);
    stat.add("at_range_min_beams", scan_at_min_beams_);
    stat.addf("saturated_ratio", "%.3f", scan_saturated_ratio_);
    if (std::isfinite(scan_front_min_m_)) {
      stat.addf("front_min_dist_m", "%.3f", scan_front_min_m_);
    } else {
      stat.add("front_min_dist_m", "inf");
    }
  }

  void diagOdom(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    using DS = diagnostic_msgs::msg::DiagnosticStatus;
    if (!checkBasicTiming(stat, odom_timing_, odom_timeout_sec_, "Odometry")) {
      return;
    }

    const double odom_elapsed = (this->now() - odom_timing_.first_rx_time).seconds();
    if (odom_has_nan_) {
      stat.summary(DS::ERROR, "Odometry contains NaN/Inf");
    } else if (odom_timing_.last_stamp_delay_sec > odom_stamp_delay_warn_sec_) {
      stat.summary(DS::WARN, "Odometry timestamp delay high");
    } else if (odom_min_rate_hz_ > 0.0 && odom_elapsed >= 0.5 &&
               odom_timing_.last_rate_hz < odom_min_rate_hz_) {
      stat.summary(DS::WARN, "Odometry frequency low (suspected packet drop)");
    } else if (odom_linear_speed_ > max_linear_speed_mps_ ||
               std::fabs(odom_angular_z_) > max_angular_speed_rps_) {
      stat.summary(DS::WARN, "Odometry speed exceeds sanity threshold");
    } else {
      stat.summary(DS::OK, "Odometry healthy");
    }

    stat.addf("pos_x", "%.3f", odom_x_);
    stat.addf("pos_y", "%.3f", odom_y_);
    stat.addf("linear_speed_mps", "%.3f", odom_linear_speed_);
    stat.addf("angular_z_rps", "%.3f", odom_angular_z_);
  }

  void diagBattery(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    using DS = diagnostic_msgs::msg::DiagnosticStatus;
    if (!checkBasicTiming(stat, battery_timing_, battery_timeout_sec_, "Battery")) {
      return;
    }

    if (battery_has_nan_) {
      stat.summary(DS::ERROR, "Battery contains NaN/Inf");
    } else if (battery_pct_ <= battery_error_pct_ || battery_volt_ <= battery_error_volt_) {
      stat.summary(DS::ERROR, "Battery critical");
    } else if (battery_pct_ <= battery_warn_pct_ || battery_volt_ <= battery_warn_volt_) {
      stat.summary(DS::WARN, "Battery low");
    } else if (battery_timing_.last_stamp_delay_sec > battery_stamp_delay_warn_sec_) {
      stat.summary(DS::WARN, "Battery timestamp delay high");
    } else {
      stat.summary(DS::OK, "Battery healthy");
    }

    stat.addf("percentage_0_to_1", "%.3f", battery_pct_);
    stat.addf("voltage_v", "%.2f", battery_volt_);
  }

  void diagHazard(diagnostic_updater::DiagnosticStatusWrapper & stat)
  {
    using DS = diagnostic_msgs::msg::DiagnosticStatus;
    if (!checkBasicTiming(stat, hazard_timing_, hazard_timeout_sec_, "Safety Hazards")) {
      return;
    }

    if (hazard_has_severe_) {
      stat.summary(DS::ERROR, "Severe hazard detected: " + hazard_summary_);
    } else if (hazard_count_ > 0) {
      stat.summary(DS::WARN, "Hazard detected: " + hazard_summary_);
    } else if (hazard_timing_.last_stamp_delay_sec > hazard_stamp_delay_warn_sec_) {
      stat.summary(DS::WARN, "Hazard timestamp delay high");
    } else {
      stat.summary(DS::OK, "No hazards detected");
    }

    stat.add("active_count", hazard_count_);
    stat.add("hazards", hazard_summary_);
  }

  // 参数
  std::string scan_topic_, odom_topic_, battery_topic_, hazard_topic_;
  double scan_timeout_sec_, scan_stamp_delay_warn_sec_, saturated_ratio_error_;
  double scan_min_rate_hz_{25.0}, odom_min_rate_hz_{25.0}, rate_window_sec_{1.0};
  double front_center_angle_deg_, front_half_angle_deg_, front_warn_distance_m_;
  double odom_timeout_sec_, odom_stamp_delay_warn_sec_, max_linear_speed_mps_, max_angular_speed_rps_;
  double battery_timeout_sec_, battery_stamp_delay_warn_sec_;
  double battery_warn_pct_, battery_error_pct_, battery_warn_volt_, battery_error_volt_;
  double hazard_timeout_sec_, hazard_stamp_delay_warn_sec_;

  // 通道状态
  ChannelTiming scan_timing_, odom_timing_, battery_timing_, hazard_timing_;
  std::size_t scan_total_beams_{0}, scan_valid_beams_{0}, scan_at_min_beams_{0};
  double scan_saturated_ratio_{0.0}, scan_front_min_m_{std::numeric_limits<double>::infinity()};

  bool odom_has_nan_{false};
  double odom_x_{0.0}, odom_y_{0.0}, odom_linear_speed_{0.0}, odom_angular_z_{0.0};

  bool battery_has_nan_{false};
  double battery_pct_{0.0}, battery_volt_{0.0};

  std::size_t hazard_count_{0};
  bool hazard_has_severe_{false};
  std::string hazard_summary_{"NONE"};

  diagnostic_updater::Updater updater_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<sensor_msgs::msg::BatteryState>::SharedPtr battery_sub_;
  rclcpp::Subscription<irobot_create_msgs::msg::HazardDetectionVector>::SharedPtr hazard_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Tb4HealthNode>());
  rclcpp::shutdown();
  return 0;
}
