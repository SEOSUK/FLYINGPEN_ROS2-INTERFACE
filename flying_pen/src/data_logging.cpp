// Canonical FlyingPen flight-data logger.
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/float64_multi_array.hpp"
#include "std_msgs/msg/string.hpp"
#include "geometry_msgs/msg/point_stamped.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <crazyflie_interfaces/msg/log_data_generic.hpp>
#include <crazyflie_interfaces/msg/position.hpp>
#include <crazyflie_interfaces/msg/position_control.hpp>
#include <motion_capture_tracking_interfaces/msg/named_pose_array.hpp>
#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cctype>
#include <cstdint>
#include <cstdlib>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <limits>
#include <map>
#include <stdexcept>
#include <string>
#include <vector>

using LogMsg = crazyflie_interfaces::msg::LogDataGeneric;
using PosesMsg = motion_capture_tracking_interfaces::msg::NamedPoseArray;
using Clock = std::chrono::steady_clock;
using std::placeholders::_1;

namespace {
std::string expand_user(const std::string & p) {
  if (!p.empty() && p[0] == '~') if (const char * h = std::getenv("HOME")) return std::string(h) + p.substr(1);
  return p;
}
std::string timestamp() {
  std::time_t raw = std::time(nullptr); std::tm tm{}; localtime_r(&raw, &tm); char s[32];
  std::strftime(s, sizeof(s), "%Y%m%d_%H%M%S", &tm); return s;
}
std::string sanitize(const std::string & v) {
  std::string r; for (char c : v) r.push_back(std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_' ? c : '_'); return r;
}
}  // namespace

class DataLoggingNode final : public rclcpp::Node {
public:
  DataLoggingNode() : Node("data_logging"), start_(Clock::now()), last_row_(start_) {
    csv_dir_ = expand_user(declare_parameter<std::string>("csv_dir", "~/hitl_ws/src/flying_pen/bag/1118_2nd"));
    cf_ns_ = declare_parameter<std::string>("cf_ns", "/cf2");
    loop_hz_ = declare_parameter<double>("loop_hz", 50.0);
    startup_check_delay_sec_ = declare_parameter<double>("startup_check_delay_sec", 15.0);
    publish_topic_ = declare_parameter<std::string>("publish_topic", "/data_logging_msg");
    robot_name_ = cf_ns_; while (!robot_name_.empty() && robot_name_.front() == '/') robot_name_.erase(robot_name_.begin());
    std::filesystem::create_directories(csv_dir_);
    const std::string start_stamp = timestamp();
    csv_path_ = (std::filesystem::path(csv_dir_) / (start_stamp + "_force_control.csv")).string();
    normal_csv_path_ = (std::filesystem::path(csv_dir_) / ("flyingpen_normal_" + start_stamp + ".csv")).string();
    csv_.open(csv_path_, std::ios::out | std::ios::trunc);
    if (!csv_) throw std::runtime_error("Cannot open " + csv_path_);
    normal_csv_.open(normal_csv_path_, std::ios::out | std::ios::trunc);
    if (!normal_csv_) throw std::runtime_error("Cannot open " + normal_csv_path_);
    write_header();
    write_normal_header();
    poses_sub_ = create_subscription<PosesMsg>("/poses", rclcpp::SensorDataQoS(), std::bind(&DataLoggingNode::poses, this, _1));
    cf_pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      cf_ns_ + "/pose", 10, std::bind(&DataLoggingNode::cf_pose, this, _1));
    bind("cf_ee_tracking", 6, &DataLoggingNode::ee_tracking_);
    bind("cf_force_raw", 4, &DataLoggingNode::force_raw_);
    bind("cf_mob_torque_bar", 6, &DataLoggingNode::torque_bar_);
    bind("cf_contact_force", 3, &DataLoggingNode::contact_force_);
    bind("cf_normal_eta", 6, &DataLoggingNode::normal_velocity_);
    bind("cf_mob_input", 6, &DataLoggingNode::mob_input_);
    bind("cf_mob_actuation", 6, &DataLoggingNode::mob_actuation_);
    bind("cf_imu_trim", 6, &DataLoggingNode::imu_acc_trim_);
    bind("flying_pen_normal_state", 6, &DataLoggingNode::normal_state_);
    bind("flying_pen_yaw_command", 1, &DataLoggingNode::yaw_command_);
    bind("flying_pen_y_dob", 6, &DataLoggingNode::y_dob_);
    bind("flying_pen_normal_evidence", 6, &DataLoggingNode::normal_evidence_);
    bind("flying_pen_normal_estimator", 6, &DataLoggingNode::normal_estimator_);
    bind("flying_pen_normal_frame_a", 6, &DataLoggingNode::normal_frame_a_);
    bind("flying_pen_normal_frame_b", 2, &DataLoggingNode::normal_frame_b_);
    bind("flying_pen_rviz_forces", 6, &DataLoggingNode::rviz_forces_);
    bind("flying_pen_mob_recovery", 5, &DataLoggingNode::mob_recovery_);
    bind("flying_pen_mob_input", 6, &DataLoggingNode::normal_mob_input_);
    cmd_position_sub_ = create_subscription<crazyflie_interfaces::msg::Position>(
      cf_ns_ + "/cmd_position", 10, std::bind(&DataLoggingNode::cmd_position, this, _1));
    position_control_sub_ = create_subscription<crazyflie_interfaces::msg::PositionControl>(
      cf_ns_ + "/cmd_position_control", 10, std::bind(&DataLoggingNode::position_control, this, _1));
    box_diagnostics_sub_ = create_subscription<std_msgs::msg::Float64MultiArray>(
      cf_ns_ + "/flying_pen/box_diagnostics", 10,
      std::bind(&DataLoggingNode::box_diagnostics, this, _1));
    tag_sub_ = create_subscription<std_msgs::msg::String>("/flying_pen/debug_log_filename_tag", 10, std::bind(&DataLoggingNode::tag, this, _1));
    publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(publish_topic_, 10);
    normal_publisher_ = create_publisher<std_msgs::msg::Float64MultiArray>(
      cf_ns_ + "/flying_pen/fp_normal", 10);
    fw_cmd_publisher_ = create_publisher<geometry_msgs::msg::PointStamped>("/fw_cmd", 10);
    startup_timer_ = create_wall_timer(
      std::chrono::duration<double>(std::max(1.0, startup_check_delay_sec_)),
      std::bind(&DataLoggingNode::check_topics, this));
    RCLCPP_INFO(get_logger(), "Flight-data CSV: %s", csv_path_.c_str());
    RCLCPP_INFO(get_logger(), "Normal-estimator CSV: %s", normal_csv_path_.c_str());
  }
  ~DataLoggingNode() override { csv_.flush(); normal_csv_.flush(); }
  double loop_hz() const { return loop_hz_; }
  void write_row() {
    const auto now = Clock::now();
    const double t = std::chrono::duration<double>(now - start_).count();
    const double dt_ms = std::chrono::duration<double, std::milli>(now - last_row_).count(); last_row_ = now;
    std::vector<double> row; row.reserve(54); row.push_back(t); row.push_back(dt_ms);
    append(row, mocap_xyz_); append(row, wall_normal_); append(row, ee_tracking_);
    append(row, force_raw_); append(row, torque_bar_); append(row, contact_force_);
    append(row, normal_velocity_); append(row, mob_input_); append(row, mob_actuation_);
    append(row, imu_acc_trim_); append(row, attitude_rpy_);
    csv_ << std::fixed << std::setprecision(9);
    for (size_t i = 0; i < row.size(); ++i) {
      csv_ << (i ? "," : "") << row[i];
    }
    csv_ << '\n';
    if (t - last_flush_sec_ >= 1.0) { csv_.flush(); last_flush_sec_ = t; }
    std_msgs::msg::Float64MultiArray msg; msg.data = row;
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto mask_missing = [this, &msg, nan](const std::string & topic, size_t first, size_t count) {
      if (!received_.at(topic)) for (size_t i=first; i<first+count; ++i) msg.data[i]=nan;
    };
    mask_missing("cf_ee_tracking", 8, 6);
    mask_missing("cf_force_raw", 14, 4);
    mask_missing("cf_mob_torque_bar", 18, 6);
    mask_missing("cf_contact_force", 24, 3);
    mask_missing("cf_normal_eta", 27, 6);
    mask_missing("cf_mob_input", 33, 6);
    mask_missing("cf_mob_actuation", 39, 6);
    mask_missing("cf_imu_trim", 45, 6);
    if (!cf_pose_received_) for (size_t i=51; i<54; ++i) msg.data[i]=nan;
    publisher_->publish(msg);
    write_normal_row(t, dt_ms);
    if (received_.at("cf_ee_tracking")) {
      geometry_msgs::msg::PointStamped fw_cmd;
      fw_cmd.header.stamp = get_clock()->now(); fw_cmd.header.frame_id = "world";
      fw_cmd.point.x = ee_tracking_[0]; fw_cmd.point.y = ee_tracking_[1]; fw_cmd.point.z = ee_tracking_[2];
      fw_cmd_publisher_->publish(fw_cmd);
    }
  }
private:
  template<size_t N> static void append(std::vector<double> & row, const std::array<double, N> & a) { row.insert(row.end(), a.begin(), a.end()); }
  template<size_t N> void bind(const std::string & topic, size_t expected, std::array<double, N> DataLoggingNode::* field) {
    received_[topic] = false;
    subscriptions_.push_back(create_subscription<LogMsg>(cf_ns_ + "/" + topic, 10,
      [this, topic, expected, field](const LogMsg::SharedPtr msg) {
        if (msg->values.size() != expected) {
          RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 2000, "%s expected %zu fields, received %zu", topic.c_str(), expected, msg->values.size()); return;
        }
        auto & dst = this->*field; for (size_t i = 0; i < N; ++i) dst[i] = msg->values[i]; received_[topic] = true;
      }));
  }
  void poses(const PosesMsg::SharedPtr msg) {
    for (const auto & p : msg->poses) {
      if (p.name == robot_name_) {
        mocap_xyz_ = {p.pose.position.x, p.pose.position.y, p.pose.position.z};
        mocap_received_ = true;
      } else if (p.name == "tilted_wall") {
        // Define the tilted-wall normal as the rigid body's local -X axis.
        const auto & q = p.pose.orientation;
        const double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
        if (norm > 1.0e-12) {
          const double x=q.x/norm, y=q.y/norm, z=q.z/norm, w=q.w/norm;
          wall_normal_ = {
            -(1.0-2.0*(y*y+z*z)),
            -2.0*(x*y+w*z),
            -2.0*(x*z-w*y)};
        }
      }
    }
  }
  void cf_pose(const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
    const auto & q = msg->pose.orientation;
    const double norm = std::sqrt(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w);
    if (norm <= 1.0e-12) return;
    const double x=q.x/norm, y=q.y/norm, z=q.z/norm, w=q.w/norm;
    const double sinr_cosp = 2.0 * (w*x + y*z);
    const double cosr_cosp = 1.0 - 2.0 * (x*x + y*y);
    const double sinp = std::clamp(2.0 * (w*y - z*x), -1.0, 1.0);
    const double siny_cosp = 2.0 * (w*z + x*y);
    const double cosy_cosp = 1.0 - 2.0 * (y*y + z*z);
    constexpr double rad_to_deg = 57.2957795130823208768;
    attitude_rpy_ = {
      std::atan2(sinr_cosp, cosr_cosp) * rad_to_deg,
      std::asin(sinp) * rad_to_deg,
      std::atan2(siny_cosp, cosy_cosp) * rad_to_deg};
    cf_pose_received_ = true;
  }
  void cmd_position(const crazyflie_interfaces::msg::Position::SharedPtr msg) {
    if (!msg) return;
    // In contact-frame velocity mode firmware interprets Position.y/z as u1/u2.
    normal_u1_des_ = msg->y;
    normal_u2_des_ = msg->z;
    cmd_position_received_ = true;
  }
  void position_control(const crazyflie_interfaces::msg::PositionControl::SharedPtr msg) {
    if (!msg) return;
    normal_force_desired_ = msg->force_desired;
    normal_velocity_mode_ =
      msg->position_mode == crazyflie_interfaces::msg::PositionControl::MODE_VELOCITY;
    position_control_received_ = true;
  }
  void box_diagnostics(const std_msgs::msg::Float64MultiArray::SharedPtr msg) {
    if (!msg || msg->data.size() < 5) return;
    box_target_z_ = msg->data[2];
    box_t1_z_hold_u2_ = msg->data[3];
    box_diagnostics_received_ = true;
  }
  void check_topics() {
    if (!mocap_received_) RCLCPP_ERROR(get_logger(), "No /poses entry for '%s'; mocap columns remain zero", robot_name_.c_str());
    if (!cf_pose_received_) RCLCPP_ERROR(get_logger(), "No data on %s/pose; attitude columns remain zero", cf_ns_.c_str());
    // The force-control debug blocks are optional and may be intentionally
    // disabled in crazyflies.yaml. Only the blocks required by the active
    // normal-estimator logger should fail the startup check.
    constexpr std::array<const char *, 9> required_normal_topics = {
      "flying_pen_normal_state",
      "flying_pen_yaw_command",
      "flying_pen_normal_evidence",
      "flying_pen_normal_estimator",
      "flying_pen_normal_frame_a",
      "flying_pen_normal_frame_b",
      "flying_pen_rviz_forces",
      "flying_pen_mob_recovery",
      "flying_pen_mob_input"};
    for (const char * topic : required_normal_topics) {
      const auto it = received_.find(topic);
      if (it == received_.end() || !it->second) {
        RCLCPP_ERROR(
          get_logger(), "No data on %s/%s; verify YAML and firmware TOC",
          cf_ns_.c_str(), topic);
      }
    }
    startup_timer_->cancel();
  }
  void tag(const std_msgs::msg::String::SharedPtr msg) {
    const std::string clean = sanitize(msg->data); if (clean.empty()) return;
    csv_.flush(); csv_.close(); const auto old = std::filesystem::path(csv_path_);
    const auto next = old.parent_path() / (timestamp() + "_force_control_" + clean + ".csv");
    std::error_code ec; std::filesystem::rename(old, next, ec);
    if (ec) { RCLCPP_ERROR(get_logger(), "CSV rename failed: %s", ec.message().c_str()); csv_.open(old, std::ios::app); }
    else { csv_path_ = next.string(); csv_.open(next, std::ios::app); RCLCPP_INFO(get_logger(), "Flight-data CSV renamed: %s", csv_path_.c_str()); }

    normal_csv_.flush(); normal_csv_.close();
    const auto normal_old = std::filesystem::path(normal_csv_path_);
    const auto normal_next = normal_old.parent_path() /
      ("flyingpen_normal_" + timestamp() + "_" + clean + ".csv");
    ec.clear(); std::filesystem::rename(normal_old, normal_next, ec);
    if (ec) {
      RCLCPP_ERROR(get_logger(), "Normal CSV rename failed: %s", ec.message().c_str());
      normal_csv_.open(normal_old, std::ios::app);
    } else {
      normal_csv_path_ = normal_next.string(); normal_csv_.open(normal_next, std::ios::app);
      RCLCPP_INFO(get_logger(), "Normal-estimator CSV renamed: %s", normal_csv_path_.c_str());
    }
  }
  void write_header() {
    csv_ << "t_sec,loggerDtMs,mocapRawX,mocapRawY,mocapRawZ,"
      "wallNormalX,wallNormalY,wallNormalZ,"
      "fwCmdX,fwCmdY,fwCmdZ,fwEePosX,fwEePosY,fwEePosZ,"
      "forceCmd,mobForceX,mobForceY,mobForceZ,"
      "mobTorqueX,mobTorqueY,mobTorqueZ,mobForceBarX,mobForceBarY,mobForceBarZ,"
      "mobForceHatCX,mobForceHatCY,mobForceHatCZ,"
      "forceNormalEstX,forceNormalEstY,forceNormalEstZ,fwEeVelX,fwEeVelY,fwEeVelZ,"
      "mobInputForceX,mobInputForceY,mobInputForceZ,mobInputTorqueX,mobInputTorqueY,mobInputTorqueZ,"
      "motorThrust1,motorThrust2,motorThrust3,motorThrust4,batteryVoltage,etaT,"
      "imuAccRawX,imuAccRawY,imuAccRawZ,imuAccTrimmedX,imuAccTrimmedY,imuAccTrimmedZ,"
      "attitudeRoll,attitudePitch,attitudeYaw\n"; csv_.flush();
  }
  void write_normal_header() {
    normal_csv_ << "t_sec,loggerDtMs,vehiclePosX,vehiclePosY,vehiclePosZ,"
      "attitudeRoll,attitudePitch,attitudeYaw,"
      "fp_normal_eePosX,fp_normal_eePosY,fp_normal_eePosZ,"
      "fp_normal_eeCmdX,fp_normal_eeCmdY,fp_normal_eeCmdZ,"
      "fp_normal_vcX,fp_normal_vcY,fp_normal_vcZ,"
      "fp_normal_fcHatX,fp_normal_fcHatY,fp_normal_fcHatZ,"
      "fp_normal_fnHat,"
      "fp_normal_nHatX,fp_normal_nHatY,fp_normal_nHatZ,"
      "fp_normal_nDotX,fp_normal_nDotY,fp_normal_nDotZ,"
      "fp_normal_kappaHat,"
      "fp_normal_t1X,fp_normal_t1Y,fp_normal_t1Z,"
      "fp_normal_t2X,fp_normal_t2Y,fp_normal_t2Z,"
      "u1_des,u2_des,forceDesired,"
      "fp_normal_fRawX,fp_normal_fRawY,fp_normal_fRawZ,"
      "fp_normal_fBarX,fp_normal_fBarY,fp_normal_fBarZ,"
      "fp_normal_mobTorqueX,fp_normal_mobTorqueY,fp_normal_mobTorqueZ,"
      "fp_normal_etaHat,fp_normal_batteryVoltage,"
      "fp_normal_mobInputForceX,fp_normal_mobInputForceY,fp_normal_mobInputForceZ,"
      "fp_normal_mobInputTorqueBodyX,fp_normal_mobInputTorqueBodyY,fp_normal_mobInputTorqueBodyZ,"
      "fp_normal_eeCmdYaw,boxTargetZ,boxT1ZHoldU2,"
      "yDobHat,yDobCorrection,yDobBaseV,yDobCommandV,yDobActive,yPidTargetV\n";
    normal_csv_.flush();
  }
  void write_normal_row(double t, double dt_ms) {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const auto value = [this, nan](const std::string & topic, double sample) {
      const auto it = received_.find(topic);
      return (it != received_.end() && it->second) ? sample : nan;
    };
    std::vector<double> row;
    row.reserve(63);
    row.push_back(t); row.push_back(dt_ms);
    for (double x : mocap_xyz_) row.push_back(mocap_received_ ? x : nan);
    for (double x : attitude_rpy_) row.push_back(cf_pose_received_ ? x : nan);
    for (double x : normal_state_) row.push_back(value("flying_pen_normal_state", x));
    for (double x : normal_evidence_) row.push_back(value("flying_pen_normal_evidence", x));
    row.push_back(value("flying_pen_normal_frame_a", normal_frame_a_[0]));
    for (double x : normal_estimator_) {
      row.push_back(value("flying_pen_normal_estimator", x));
    }
    row.push_back(value("flying_pen_normal_frame_a", normal_frame_a_[1]));
    for (size_t i = 2; i < normal_frame_a_.size(); ++i) {
      row.push_back(value("flying_pen_normal_frame_a", normal_frame_a_[i]));
    }
    for (double x : normal_frame_b_) row.push_back(value("flying_pen_normal_frame_b", x));
    const bool contact_velocity_command =
      cmd_position_received_ && position_control_received_ && normal_velocity_mode_;
    row.push_back(contact_velocity_command ? normal_u1_des_ : nan);
    row.push_back(contact_velocity_command ? normal_u2_des_ : nan);
    row.push_back(position_control_received_ ? normal_force_desired_ : nan);
    for (double x : rviz_forces_) row.push_back(value("flying_pen_rviz_forces", x));
    for (double x : mob_recovery_) row.push_back(value("flying_pen_mob_recovery", x));
    for (double x : normal_mob_input_) row.push_back(value("flying_pen_mob_input", x));
    row.push_back(value("flying_pen_yaw_command", yaw_command_[0]));
    row.push_back(box_diagnostics_received_ ? box_target_z_ : nan);
    row.push_back(box_diagnostics_received_ ? box_t1_z_hold_u2_ : nan);
    for (double x : y_dob_) row.push_back(value("flying_pen_y_dob", x));

    normal_csv_ << std::fixed << std::setprecision(9);
    for (size_t i = 0; i < row.size(); ++i) normal_csv_ << (i ? "," : "") << row[i];
    normal_csv_ << '\n';
    if (t - normal_last_flush_sec_ >= 1.0) {
      normal_csv_.flush();
      normal_last_flush_sec_ = t;
    }

    std_msgs::msg::Float64MultiArray aggregate;
    aggregate.data.assign(row.begin() + 8, row.end());
    normal_publisher_->publish(aggregate);
  }
  std::string csv_dir_, csv_path_, normal_csv_path_, cf_ns_, robot_name_, publish_topic_;
  std::ofstream csv_, normal_csv_;
  double loop_hz_{50.0}, startup_check_delay_sec_{15.0}, last_flush_sec_{0.0}; Clock::time_point start_, last_row_;
  double normal_last_flush_sec_{0.0};
  bool mocap_received_{false}, cf_pose_received_{false};
  bool cmd_position_received_{false}, position_control_received_{false};
  bool box_diagnostics_received_{false};
  bool normal_velocity_mode_{false};
  double normal_u1_des_{0.0}, normal_u2_des_{0.0}, normal_force_desired_{0.0};
  double box_target_z_{std::numeric_limits<double>::quiet_NaN()};
  double box_t1_z_hold_u2_{std::numeric_limits<double>::quiet_NaN()};
  std::array<double,3> mocap_xyz_{0.0,0.0,0.0}, wall_normal_{0.0,0.0,0.0}, contact_force_{0.0,0.0,0.0};
  std::array<double,4> force_raw_{0.0,0.0,0.0,0.0};
  std::array<double,6> ee_tracking_{0.0,0.0,0.0,0.0,0.0}, torque_bar_{0.0,0.0,0.0,0.0,0.0};
  std::array<double,6> normal_velocity_{0.0,0.0,0.0,0.0,0.0};
  std::array<double,6> mob_input_{0.0,0.0,0.0,0.0,0.0}, mob_actuation_{0.0,0.0,0.0,0.0,0.0};
  std::array<double,6> imu_acc_trim_{0.0,0.0,0.0,0.0,0.0};
  std::array<double,6> normal_state_{0.0,0.0,0.0,0.0,0.0};
  std::array<double,1> yaw_command_{0.0};
  std::array<double,6> y_dob_{0.0,0.0,0.0,0.0,0.0,0.0};
  std::array<double,6> normal_evidence_{0.0,0.0,0.0,0.0,0.0};
  std::array<double,6> normal_estimator_{0.0,0.0,0.0,0.0,0.0};
  std::array<double,6> normal_frame_a_{0.0,0.0,0.0,0.0,0.0};
  std::array<double,2> normal_frame_b_{0.0,0.0};
  std::array<double,6> rviz_forces_{0.0,0.0,0.0,0.0,0.0};
  std::array<double,5> mob_recovery_{0.0,0.0,0.0,0.0};
  std::array<double,6> normal_mob_input_{0.0,0.0,0.0,0.0,0.0};
  std::array<double,3> attitude_rpy_{0.0,0.0,0.0};
  std::map<std::string,bool> received_; std::vector<rclcpp::Subscription<LogMsg>::SharedPtr> subscriptions_;
  rclcpp::Subscription<PosesMsg>::SharedPtr poses_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr cf_pose_sub_;
  rclcpp::Subscription<crazyflie_interfaces::msg::Position>::SharedPtr cmd_position_sub_;
  rclcpp::Subscription<crazyflie_interfaces::msg::PositionControl>::SharedPtr position_control_sub_;
  rclcpp::Subscription<std_msgs::msg::Float64MultiArray>::SharedPtr box_diagnostics_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr tag_sub_;
  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr publisher_, normal_publisher_;
  rclcpp::TimerBase::SharedPtr startup_timer_;
  rclcpp::Publisher<geometry_msgs::msg::PointStamped>::SharedPtr fw_cmd_publisher_;
};

int main(int argc, char ** argv) {
  rclcpp::init(argc, argv); auto node = std::make_shared<DataLoggingNode>(); rclcpp::Rate rate(node->loop_hz());
  while (rclcpp::ok()) { rclcpp::spin_some(node); node->write_row(); rate.sleep(); } rclcpp::shutdown(); return 0;
}
