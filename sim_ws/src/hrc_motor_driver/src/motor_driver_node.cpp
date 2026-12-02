#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <deque>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>
#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "hrc_interfaces/msg/joint_command.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "hrc_motor_driver/backend_lock.hpp"
#include "hrc_motor_driver/motor_math.hpp"
#ifdef HRC_WITH_UNITREE
#include "serialPort/SerialPort.h"
#include "unitreeMotor/unitreeMotor.h"

using Command = hrc_interfaces::msg::JointCommand;
using Status = diagnostic_msgs::msg::DiagnosticStatus;
using Diagnostic = diagnostic_msgs::msg::DiagnosticArray;
using Steady = std::chrono::steady_clock;
static double seconds(Steady::duration duration) { return std::chrono::duration<double>(duration).count(); }
static const std::array<std::string, 4> names = {"Leg_1_Hip", "Leg_2_Hip", "Leg_3_Hip", "Leg_4_Hip"};

class MotorDriver : public rclcpp::Node {
 public:
  MotorDriver() : Node("motor_driver_node") {
    if (get_parameter("use_sim_time").as_bool()) throw std::runtime_error("Hardware requires use_sim_time=false");
    calibration_mode_ = declare_parameter("calibration_mode", false);
    if (!declare_parameter("hardware_configured", false) || !declare_parameter("estop_verified", false))
      throw std::runtime_error("Hardware blocked: complete docs/HARDWARE_SETUP.md and configure hardware_configured/estop_verified");
    const auto ports = declare_parameter<std::vector<std::string>>("ports", {"", "", "", ""});
    ids_ = declare_parameter<std::vector<int64_t>>("motor_ids", {-1, -1, -1, -1});
    auto ratios = declare_parameter<std::vector<double>>("gear_ratios", {6.33, 6.33, 6.33, 6.33});
    auto signs = declare_parameter<std::vector<double>>("directions", {0, 0, 0, 0});
    auto offsets = declare_parameter<std::vector<double>>("encoder_offsets", {0, 0, 0, 0});
    lower_ = declare_parameter<std::vector<double>>("limits.lower", {-1.570796327, -1.047197551, -1.570796327, -1.570796327});
    upper_ = declare_parameter<std::vector<double>>("limits.upper", {1.047197551, 1.570796327, 1.047197551, 1.047197551});
    for (auto size : {ports.size(), ids_.size(), ratios.size(), signs.size(), offsets.size(), lower_.size(), upper_.size()})
      if (size != 4) throw std::runtime_error("Exactly four motors/limits required");
    velocity_limit_ = positive("limits.velocity", 4.0);
    torque_limit_ = positive("limits.effort", 5.0);
    kp_limit_ = positive("limits.kp", 30.0);
    kd_limit_ = positive("limits.kd", 2.0);
    measured_velocity_ = positive("limits.feedback_velocity", 12.0);
    margin_ = positive("limits.position_margin", 0.15);
    temperature_limit_ = positive("temperature_limit", 60.0);
    timeout_ = positive("command_timeout", 0.15);
    rate_ = positive("rate", 250.0);
    const auto serial_timeout = declare_parameter<int>("serial_timeout_us", 800);
    if (serial_timeout < 1 || serial_timeout > 1000 || rate_ > 250)
      throw std::runtime_error("Require serial timeout 1..1000 us and loop rate <=250 Hz");
    std::set<std::pair<std::string, int64_t>> addresses;
    // Validate all configuration before opening any device.
    for (size_t i = 0; i < 4; ++i) {
      if (ports[i].empty() || ids_[i] < 0 || ids_[i] > 14 || !std::isfinite(ratios[i]) || ratios[i] <= 0 ||
          (signs[i] != 1 && signs[i] != -1) || !std::isfinite(offsets[i]) ||
          !std::isfinite(lower_[i]) || !std::isfinite(upper_[i]) || lower_[i] >= upper_[i] ||
          !addresses.emplace(ports[i], ids_[i]).second)
        throw std::runtime_error("Invalid calibration or duplicate port/ID");
      calibration_[i] = {ratios[i], signs[i], offsets[i]};
    }
    for (size_t i = 0; i < 4; ++i) {
      if (!buses_.count(ports[i])) buses_[ports[i]] = std::make_shared<SerialPort>(ports[i], 16, 4000000, serial_timeout);
      serial_[i] = buses_.at(ports[i]);
    }
    auto qos = rclcpp::QoS(1).reliable().durability_volatile();
    feedback_pub_ = create_publisher<sensor_msgs::msg::JointState>("/joint_states", qos);
    status_pub_ = create_publisher<Diagnostic>("/motor_status", qos);
    timing_pub_ = create_publisher<Diagnostic>("/controller/timing", 10);
    if (calibration_mode_)
      encoder_pub_ = create_publisher<sensor_msgs::msg::JointState>("/calibration/encoders", qos);
    else
      subscription_ = create_subscription<Command>("/joint_commands_safe", qos,
          [this](Command::ConstSharedPtr msg) { receive(*msg); });
    parameter_guard_ = add_on_set_parameters_callback([](const std::vector<rclcpp::Parameter> &) {
      rcl_interfaces::msg::SetParametersResult result;
      result.successful = false;
      result.reason = "Parameters are startup-only; disable and restart with reviewed YAML";
      return result;
    });
    last_tick_ = Steady::now();
    timer_ = create_wall_timer(std::chrono::duration<double>(1 / rate_), [this] { tick(); });
    status_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { publish_status(); });
    timing_timer_ = create_wall_timer(std::chrono::seconds(1), [this] { publish_timing(); });
    RCLCPP_INFO(get_logger(), "%s", calibration_mode_ ?
        "CALIBRATION: zero effort/gains only; no command subscription; estimated position limits bypassed" :
        "DISABLED: four GO-M8010-6 motors configured; awaiting fresh feedback and explicit arming");
  }

  ~MotorDriver() override { zero_all(); }

 private:
  double positive(const std::string &name, double initial) {
    double value = declare_parameter(name, initial);
    if (!std::isfinite(value) || value <= 0) throw std::runtime_error(name + " must be finite and positive");
    return value;
  }

  std::string command_error(const Command &c) const {
    if (c.joint_names != names) return "joint names/order mismatch";
    if (c.enable && c.reset_fault) return "reset while enabled";
    for (size_t i = 0; i < 4; ++i) {
      for (double value : {c.position[i], c.velocity[i], c.effort[i], c.kp[i], c.kd[i]})
        if (!std::isfinite(value)) return "non-finite command";
      if ((c.enable && (c.position[i] < lower_[i] || c.position[i] > upper_[i])) ||
          std::abs(c.velocity[i]) > velocity_limit_ || std::abs(c.effort[i]) > torque_limit_ ||
          c.kp[i] < 0 || c.kp[i] > kp_limit_ || c.kd[i] < 0 || c.kd[i] > kd_limit_)
        return "hard command limit";
      if (!c.enable && (c.velocity[i] != 0 || c.effort[i] != 0 || c.kp[i] != 0 || c.kd[i] != 0))
        return "disabled command must have zero velocity, effort and gains";
    }
    return "";
  }

  void trip(const std::string &reason) {
    if (fault_.empty()) {
      fault_ = reason;
      RCLCPP_ERROR(get_logger(), "FAULT: %s", reason.c_str());
    }
  }

  void receive(const Command &c) {
    auto error = command_error(c);
    const int64_t stamp = static_cast<int64_t>(c.header.stamp.sec) * 1000000000LL + c.header.stamp.nanosec;
    double age = (now().nanoseconds() - stamp) / 1e9;
    if (c.header.stamp.nanosec >= 1000000000 || stamp <= 0 || stamp <= last_stamp_ || age < -0.05 || age > timeout_)
      error = "stale, future or replayed timestamp";
    if (!error.empty()) { trip(error); enabled_ = false; return; }
    last_stamp_ = stamp;
    command_ = c;
    received_ = Steady::now();
    have_command_ = true;
    if (c.reset_fault && feedback_ok_ && seconds(received_ - feedback_time_) < timeout_)
      fault_.clear();
  }

  MotorCmd packet(size_t i, bool active) const {
    MotorCmd cmd{};
    cmd.motorType = MotorType::GO_M8010_6;
    cmd.mode = queryMotorMode(cmd.motorType, MotorMode::FOC);
    cmd.id = ids_[i];
    cmd.q = cmd.dq = cmd.tau = cmd.kp = cmd.kd = 0;
    if (active && !calibration_mode_) {
      const auto &cal = calibration_[i];
      double scale = hrc::torque_scale(command_.effort[i], command_.kp[i], command_.kd[i],
                                     command_.position[i] - q_[i], command_.velocity[i] - dq_[i], torque_limit_);
      cmd.q = cal.rotor_position(command_.position[i]);
      cmd.dq = cal.rotor_velocity(command_.velocity[i]);
      cmd.tau = cal.rotor_effort(command_.effort[i] * scale);
      cmd.kp = cal.rotor_gain(command_.kp[i] * scale);
      cmd.kd = cal.rotor_gain(command_.kd[i] * scale);
    }
    return cmd;
  }

  void zero_all() noexcept {
    for (size_t i = 0; i < 4; ++i) {
      if (!serial_[i]) continue;
      try {
        auto cmd = packet(i, false);
        MotorData data{};
        data.motorType = MotorType::GO_M8010_6;
        serial_[i]->sendRecv(&cmd, &data);
      } catch (...) { /* A failed bus cannot deliver a stop: physical E-stop required. */ }
    }
  }

  void tick() {
    const auto start = Steady::now();
    intervals_.push_back(seconds(start - last_tick_));
    last_tick_ = start;
    if (intervals_.size() > static_cast<size_t>(rate_ * 5)) intervals_.pop_front();
    const auto old_fault = fault_;
    if (have_command_ && command_.enable && intervals_.back() > timeout_) trip("control loop watchdog");
    if (have_command_ && command_.enable && seconds(start - received_) > timeout_) trip("safe command watchdog");
    if (have_command_ && command_.enable && (!feedback_ok_ || seconds(start - feedback_time_) > timeout_))
      trip("feedback watchdog");
    if (count_publishers("/joint_states") > 1 || count_publishers("/joint_commands_safe") > 1)
      trip("duplicate backend or safe command publisher");
    enabled_ = have_command_ && command_.enable && fault_.empty() && feedback_ok_ &&
               seconds(start - feedback_time_) <= timeout_;
    feedback_ok_ = true;
    for (size_t i = 0; i < 4; ++i) {
      auto cmd = packet(i, enabled_ && fault_.empty());
      MotorData data{};
      data.motorType = MotorType::GO_M8010_6;
      bool ok = false;
      try { ok = serial_[i]->sendRecv(&cmd, &data); }
      catch (const std::exception &error) { trip(std::string("serial: ") + error.what()); }
      if (!ok || !data.correct || data.motor_id != ids_[i]) {
        feedback_ok_ = false;
        trip("missing/corrupt/wrong-ID motor feedback");
        continue;
      }
      rotor_q_[i] = data.q;
      rotor_dq_[i] = data.dq;
      rotor_tau_[i] = data.tau;
      q_[i] = calibration_[i].position(data.q);
      dq_[i] = calibration_[i].velocity(data.dq);
      tau_[i] = calibration_[i].effort(data.tau);
      temperatures_[i] = data.temp;
      errors_[i] = data.merror;
      bool healthy = std::isfinite(q_[i]) && std::isfinite(dq_[i]) && std::isfinite(tau_[i]) &&
        (calibration_mode_ || (q_[i] >= lower_[i] - margin_ && q_[i] <= upper_[i] + margin_)) &&
        std::abs(dq_[i]) <= measured_velocity_ && std::abs(tau_[i]) <= torque_limit_ * 1.1 &&
        data.temp < temperature_limit_ && data.merror == 0;
      if (!healthy) { feedback_ok_ = false; trip("motor fault or measured hard limit"); }
    }
    // On an emerging fault, also stop motors already visited in this bus cycle.
    if (!fault_.empty() && enabled_) zero_all();
    enabled_ = enabled_ && fault_.empty();
    if (feedback_ok_) {
      feedback_time_ = Steady::now();
      sensor_msgs::msg::JointState msg;
      msg.header.stamp = now();
      msg.name.assign(names.begin(), names.end());
      msg.position.assign(q_.begin(), q_.end());
      msg.velocity.assign(dq_.begin(), dq_.end());
      msg.effort.assign(tau_.begin(), tau_.end());
      feedback_pub_->publish(msg);
      if (encoder_pub_) {
        msg.position.assign(rotor_q_.begin(), rotor_q_.end());
        msg.velocity.assign(rotor_dq_.begin(), rotor_dq_.end());
        msg.effort.assign(rotor_tau_.begin(), rotor_tau_.end());
        encoder_pub_->publish(msg);
      }
    }
    if (fault_ != old_fault) publish_status();
  }

  static void value(Status &status, const std::string &key, const std::string &v) {
    diagnostic_msgs::msg::KeyValue pair;
    pair.key = key; pair.value = v; status.values.push_back(pair);
  }

  void publish_status() {
    Diagnostic msg;
    msg.header.stamp = now();
    Status backend;
    backend.name = "hrc/backend";
    backend.hardware_id = "unitree";
    backend.level = fault_.empty() ? (feedback_ok_ ? Status::OK : Status::WARN) : Status::ERROR;
    backend.message = fault_.empty() ? (enabled_ ? "enabled" : "disabled") : fault_;
    value(backend, "enabled", enabled_ ? "true" : "false");
    value(backend, "backend", "unitree");
    value(backend, "calibration_mode", calibration_mode_ ? "true" : "false");
    msg.status.push_back(backend);
    for (size_t i = 0; i < 4; ++i) {
      Status status = backend;
      status.name = "hrc/" + names[i];
      status.hardware_id = std::to_string(ids_[i]);
      value(status, "temperature_c", std::to_string(temperatures_[i]));
      value(status, "motor_error", std::to_string(errors_[i]));
      value(status, "rotor_q", std::to_string(calibration_[i].rotor_position(q_[i])));
      value(status, "effort_nm", std::to_string(tau_[i]));
      value(status, "feedback_valid", feedback_ok_ ? "true" : "false");
      msg.status.push_back(status);
    }
    status_pub_->publish(msg);
  }

  void publish_timing() {
    if (intervals_.empty()) return;
    double total = 0, maximum = 0;
    int late = 0;
    for (double dt : intervals_) { total += dt; maximum = std::max(maximum, dt); late += dt > 1.5 / rate_; }
    Status status;
    status.name = "hrc/timing/motor_driver_node";
    status.message = "steady-clock rolling 5 second measurements";
    value(status, "target_hz", std::to_string(rate_));
    value(status, "measured_hz", std::to_string(intervals_.size() / total));
    value(status, "max_interval_ms", std::to_string(maximum * 1000));
    value(status, "late_intervals", std::to_string(late));
    value(status, "samples", std::to_string(intervals_.size()));
    Diagnostic msg; msg.header.stamp = now(); msg.status.push_back(status); timing_pub_->publish(msg);
  }

  hrc::BackendLock ownership_;
  std::map<std::string, std::shared_ptr<SerialPort>> buses_;
  std::array<std::shared_ptr<SerialPort>, 4> serial_;
  std::array<hrc::Calibration, 4> calibration_{};
  std::vector<int64_t> ids_;
  std::vector<double> lower_, upper_;
  std::array<double, 4> q_{}, dq_{}, tau_{};
  std::array<double, 4> rotor_q_{}, rotor_dq_{}, rotor_tau_{};
  std::array<int, 4> temperatures_{}, errors_{};
  double velocity_limit_, torque_limit_, kp_limit_, kd_limit_, measured_velocity_, margin_;
  double temperature_limit_, timeout_, rate_;
  bool have_command_ = false, feedback_ok_ = false, enabled_ = false;
  bool calibration_mode_ = false;
  int64_t last_stamp_ = -1;
  std::string fault_;
  Command command_;
  Steady::time_point received_{}, feedback_time_{}, last_tick_{};
  std::deque<double> intervals_;
  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr feedback_pub_, encoder_pub_;
  rclcpp::Publisher<Diagnostic>::SharedPtr status_pub_, timing_pub_;
  rclcpp::Subscription<Command>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr timer_, status_timer_, timing_timer_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr parameter_guard_;
};
#endif

int main(int argc, char **argv) {
#ifdef HRC_WITH_UNITREE
  rclcpp::init(argc, argv);
  int result = 0;
  try { rclcpp::spin(std::make_shared<MotorDriver>()); }
  catch (const std::exception &error) { std::cerr << error.what() << '\n'; result = 1; }
  rclcpp::shutdown();
  return result;
#else
  (void)argc; (void)argv;
  std::cerr << "Hardware backend unavailable: rebuild with -DUNITREE_SDK_PATH=/path/to/unitree_actuator_sdk. See docs/HARDWARE_SETUP.md\n";
  return 1;
#endif
}
