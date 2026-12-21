// ros2_control controller running the DFSM law on the LLE joints in Gazebo (or on any
// effort-commanded hardware), at the controller manager rate (1 kHz in dfsm_controllers.yaml).
#pragma once

#include <array>
#include <cstdint>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include "controller_interface/controller_interface.hpp"
#include "lle_dfsm/dfsm_core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "realtime_tools/realtime_buffer.h"
#include "realtime_tools/realtime_publisher.h"
#include "std_msgs/msg/float64_multi_array.hpp"

namespace lle_dfsm
{

class DfsmController : public controller_interface::ControllerInterface
{
public:
  controller_interface::CallbackReturn on_init() override;
  controller_interface::InterfaceConfiguration command_interface_configuration() const override;
  controller_interface::InterfaceConfiguration state_interface_configuration() const override;
  controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State &) override;
  controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State &) override;
  controller_interface::return_type update(const rclcpp::Time & time,
    const rclcpp::Duration & period) override;

private:
  using Msg = std_msgs::msg::Float64MultiArray;

  struct Joint
  {
    std::string name;
    int type{0};             // 0 hip, 1 knee
    double sign{1.0};        // paper convention (deg) = sign * joint angle (rad) * 180 / pi
    double phase{0.0};       // cycle fraction added to the reference time
    JointModel model;
    CurrentDrive drive;
    DualScheduler scheduler;
    TrialMetrics metrics;
    double q0{0.0}, prev_v{0.0}, acc{0.0};
    double u{0.0}, k{0.0}, phi{0.0}, r{0.0}, q{0.0};
    std::size_t pos{0}, vel{0}, cmd{0};
  };
  struct Hold
  {
    std::string name;
    std::size_t pos{0}, vel{0}, cmd{0};
  };
  // Trial request: id, seed, load code, then (k, phi) per joint type; NaN = scheduled.
  // Optional ranges replace the configured ones from this trial on.
  struct Request
  {
    double id{0.0}, seed{0.0};
    int load{0};
    std::array<double, 4> settings{};
    bool has_ranges{false};
    std::array<Ranges, 2> ranges{};
    bool valid{false};
  };

  void apply_settings(const std::array<double, 4> & settings);

  std::vector<Joint> joints_;
  std::vector<Hold> holds_;
  std::array<Ranges, 2> ranges_{};
  std::array<double, 4> idle_settings_{};
  double dt_{0.001}, period_{2.5}, startup_{3.0}, trial_duration_{20.0};
  double vlim_{12.0}, lambda1_{625.0}, lambda2_{50.0}, fuzzy_bw_{50.0}, acc_decay_{0.0};
  double hold_kp_{20.0}, hold_kd_{0.5};
  std::array<double, 3> noise_std_{};
  std::array<std::vector<double>, 2> reference_{};

  // run-time state
  double t_{0.0}, ref_t_{0.0};
  bool trial_active_{false}, trial_armed_{false};
  double trial_t_{0.0};
  Request trial_{};
  LoadSchedule load_{};
  std::mt19937_64 rng_;
  std::normal_distribution<double> normal_{0.0, 1.0};
  int decimation_{10}, tick_{0};
  std::vector<double> pending_result_;

  realtime_tools::RealtimeBuffer<Request> request_buffer_;
  rclcpp::Subscription<Msg>::SharedPtr request_sub_;
  std::shared_ptr<rclcpp::Publisher<Msg>> result_pub_raw_, state_pub_raw_;
  std::unique_ptr<realtime_tools::RealtimePublisher<Msg>> result_pub_, state_pub_;
};

}  // namespace lle_dfsm
