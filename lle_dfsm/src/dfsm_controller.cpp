#include "lle_dfsm/dfsm_controller.hpp"

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "pluginlib/class_list_macros.hpp"

namespace lle_dfsm
{

using controller_interface::CallbackReturn;
using controller_interface::InterfaceConfiguration;
using controller_interface::interface_configuration_type;

namespace
{
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
const std::vector<double> kHipWbds01{21.512, 19.001, -3.136, -2.851, -1.094, -0.608, 1.993,
  -0.468, -0.123};
const std::vector<double> kKneeWbds01{-23.336, 1.033, 24.393, 17.376, -5.320, 2.236, -5.523,
  2.016, -0.929};
}  // namespace

CallbackReturn DfsmController::on_init()
{
  try {
    auto_declare<std::vector<std::string>>("joints",
      {"j_hip_r", "j_knee_r", "j_hip_l", "j_knee_l"});
    auto_declare<std::vector<std::string>>("joint_types", {"hip", "knee", "hip", "knee"});
    auto_declare<std::vector<double>>("joint_signs", {1.0, 1.0, 1.0, 1.0});
    auto_declare<std::vector<double>>("phase_offsets", {0.0, 0.0, 0.5, 0.5});
    auto_declare<std::vector<std::string>>("hold_joints", {"j_foot_r", "j_foot_l"});
    auto_declare<double>("hold_kp", 20.0);
    auto_declare<double>("hold_kd", 0.5);
    auto_declare<double>("period", 2.5);
    auto_declare<double>("startup_time", 3.0);
    auto_declare<double>("trial_duration", 20.0);
    auto_declare<std::vector<double>>("reference_hip", kHipWbds01);
    auto_declare<std::vector<double>>("reference_knee", kKneeWbds01);
    // Model used by the control law, [b, a3, a2, a1, a0] (deg/V); see drive_model().
    auto_declare<std::vector<double>>("model_hip", {28.648, 0.0011710, 0.11760, 0.067860, 1.7860});
    auto_declare<std::vector<double>>("model_knee", {14.324, 0.00023319, 0.023819, 0.054548, 0.45480});
    // Current-mode drive: torque per volt and torque bandwidth, per joint type.
    auto_declare<std::vector<double>>("torque_per_volt", {0.5, 0.25});
    auto_declare<double>("drive_bandwidth", 100.0);
    auto_declare<double>("voltage_limit", 12.0);
    auto_declare<double>("lambda1", 625.0);
    auto_declare<double>("lambda2", 50.0);
    auto_declare<double>("fuzzy_filter_bandwidth", 50.0);
    auto_declare<double>("acceleration_filter_bandwidth", 300.0);
    // [k_min, k_max, phi_min, phi_max] from the Bayesian range search (bo_range_search).
    auto_declare<std::vector<double>>("ranges_hip", {4.625, 8.0, 200.0, 425.0});
    auto_declare<std::vector<double>>("ranges_knee", {5.75, 8.0, 200.0, 350.0});
    // Settings outside trials: dual | gain | layer | fixed (fixed_gain / fixed_layer apply).
    auto_declare<std::string>("mode", "dual");
    auto_declare<double>("fixed_gain", 8.0);
    auto_declare<double>("fixed_layer", 200.0);
    auto_declare<std::vector<double>>("noise_std", {0.02, 0.5, 10.0});
    auto_declare<int>("state_publish_decimation", 10);
  } catch (const std::exception & e) {
    fprintf(stderr, "DfsmController on_init: %s\n", e.what());
    return CallbackReturn::ERROR;
  }
  return CallbackReturn::SUCCESS;
}

InterfaceConfiguration DfsmController::command_interface_configuration() const
{
  InterfaceConfiguration cfg{interface_configuration_type::INDIVIDUAL, {}};
  for (const auto & j : joints_) {cfg.names.push_back(j.name + "/" + hardware_interface::HW_IF_EFFORT);}
  for (const auto & h : holds_) {cfg.names.push_back(h.name + "/" + hardware_interface::HW_IF_EFFORT);}
  return cfg;
}

InterfaceConfiguration DfsmController::state_interface_configuration() const
{
  InterfaceConfiguration cfg{interface_configuration_type::INDIVIDUAL, {}};
  auto add = [&cfg](const std::string & n) {
      cfg.names.push_back(n + "/" + hardware_interface::HW_IF_POSITION);
      cfg.names.push_back(n + "/" + hardware_interface::HW_IF_VELOCITY);
    };
  for (const auto & j : joints_) {add(j.name);}
  for (const auto & h : holds_) {add(h.name);}
  return cfg;
}

CallbackReturn DfsmController::on_configure(const rclcpp_lifecycle::State &)
{
  auto node = get_node();
  try {
    const auto names = node->get_parameter("joints").as_string_array();
    const auto types = node->get_parameter("joint_types").as_string_array();
    const auto signs = node->get_parameter("joint_signs").as_double_array();
    const auto phases = node->get_parameter("phase_offsets").as_double_array();
    if (types.size() != names.size() || signs.size() != names.size() ||
      phases.size() != names.size())
    {
      throw std::invalid_argument("joints, joint_types, joint_signs and phase_offsets differ in length");
    }
    const auto rate = get_update_rate();
    dt_ = rate > 0 ? 1.0 / rate : 0.001;
    period_ = node->get_parameter("period").as_double();
    startup_ = node->get_parameter("startup_time").as_double();
    trial_duration_ = node->get_parameter("trial_duration").as_double();
    vlim_ = node->get_parameter("voltage_limit").as_double();
    lambda1_ = node->get_parameter("lambda1").as_double();
    lambda2_ = node->get_parameter("lambda2").as_double();
    fuzzy_bw_ = node->get_parameter("fuzzy_filter_bandwidth").as_double();
    const double acc_bw = node->get_parameter("acceleration_filter_bandwidth").as_double();
    acc_decay_ = acc_bw > 0.0 ? std::exp(-acc_bw * dt_) : 0.0;
    hold_kp_ = node->get_parameter("hold_kp").as_double();
    hold_kd_ = node->get_parameter("hold_kd").as_double();
    reference_[0] = node->get_parameter("reference_hip").as_double_array();
    reference_[1] = node->get_parameter("reference_knee").as_double_array();
    const auto ktv = node->get_parameter("torque_per_volt").as_double_array();
    const double wc = node->get_parameter("drive_bandwidth").as_double();
    if (ktv.size() != 2) {throw std::invalid_argument("torque_per_volt needs [hip, knee]");}
    std::array<JointModel, 2> models{
      JointModel::from_vector(node->get_parameter("model_hip").as_double_array()),
      JointModel::from_vector(node->get_parameter("model_knee").as_double_array())};
    for (int t = 0; t < 2; ++t) {
      const auto r = node->get_parameter(t == 0 ? "ranges_hip" : "ranges_knee").as_double_array();
      if (r.size() != 4 || r[0] > r[1] || r[2] > r[3] || r[2] <= 0.0) {
        throw std::invalid_argument("ranges need [k_min, k_max, phi_min, phi_max]");
      }
      ranges_[t] = {r[0], r[1], r[2], r[3]};
    }
    const auto noise = node->get_parameter("noise_std").as_double_array();
    if (noise.size() != 3) {throw std::invalid_argument("noise_std needs 3 values");}
    noise_std_ = {noise[0], noise[1], noise[2]};
    decimation_ = std::max<int>(1, node->get_parameter("state_publish_decimation").as_int());

    const auto mode = node->get_parameter("mode").as_string();
    const double fg = node->get_parameter("fixed_gain").as_double();
    const double fl = node->get_parameter("fixed_layer").as_double();
    double g = kNaN, l = kNaN;
    if (mode == "fixed") {g = fg; l = fl;} else if (mode == "gain") {l = fl;} else if (mode == "layer") {
      g = fg;
    } else if (mode != "dual") {
      throw std::invalid_argument("mode must be dual, gain, layer or fixed");
    }
    idle_settings_ = {g, l, g, l};

    joints_.clear();
    for (std::size_t i = 0; i < names.size(); ++i) {
      Joint j;
      j.name = names[i];
      if (types[i] != "hip" && types[i] != "knee") {
        throw std::invalid_argument("joint_types must be hip or knee");
      }
      j.type = types[i] == "hip" ? 0 : 1;
      j.sign = signs[i];
      j.phase = phases[i];
      j.model = models[j.type];
      j.drive = CurrentDrive(ktv[j.type], wc, dt_);
      joints_.push_back(j);
    }
    holds_.clear();
    const auto hold_names = node->get_parameter("hold_joints").as_string_array();
    for (const auto & n : hold_names) {
      holds_.push_back(Hold{n});
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(node->get_logger(), "configure: %s", e.what());
    return CallbackReturn::ERROR;
  }

  request_sub_ = node->create_subscription<Msg>("~/trial_request", rclcpp::SystemDefaultsQoS(),
      [this](const Msg::SharedPtr msg) {
        const auto & d = msg->data;
        if (d.size() != 7 && d.size() != 15) {
          RCLCPP_WARN(get_node()->get_logger(),
          "trial_request needs [id, seed, load, k_hip, phi_hip, k_knee, phi_knee] and "
          "optionally the ranges [k_min, k_max, phi_min, phi_max] of the hip, then the knee");
          return;
        }
        Request r;
        r.id = d[0];
        r.seed = d[1];
        r.load = static_cast<int>(d[2]);
        for (int i = 0; i < 4; ++i) {r.settings[i] = d[3 + i];}
        r.has_ranges = d.size() == 15;
        for (int t = 0; r.has_ranges && t < 2; ++t) {
          r.ranges[t] = {d[7 + 4 * t], d[8 + 4 * t], d[9 + 4 * t], d[10 + 4 * t]};
          if (!(r.ranges[t].k_min <= r.ranges[t].k_max && 0.0 < r.ranges[t].phi_min &&
            r.ranges[t].phi_min <= r.ranges[t].phi_max))
          {
            RCLCPP_WARN(get_node()->get_logger(), "trial_request: invalid ranges");
            return;
          }
        }
        r.valid = true;
        request_buffer_.writeFromNonRT(r);
      });
  result_pub_raw_ = node->create_publisher<Msg>("~/trial_result", rclcpp::QoS(10).reliable());
  state_pub_raw_ = node->create_publisher<Msg>("~/state", rclcpp::SystemDefaultsQoS());
  result_pub_ = std::make_unique<realtime_tools::RealtimePublisher<Msg>>(result_pub_raw_);
  state_pub_ = std::make_unique<realtime_tools::RealtimePublisher<Msg>>(state_pub_raw_);
  RCLCPP_INFO(node->get_logger(), "DFSM on %zu joints at %.0f Hz, mode %s", joints_.size(),
    1.0 / dt_, node->get_parameter("mode").as_string().c_str());
  return CallbackReturn::SUCCESS;
}

void DfsmController::apply_settings(const std::array<double, 4> & s)
{
  for (auto & j : joints_) {
    j.scheduler = DualScheduler(ranges_[j.type], s[2 * j.type], s[2 * j.type + 1], dt_, fuzzy_bw_);
  }
}

CallbackReturn DfsmController::on_activate(const rclcpp_lifecycle::State &)
{
  // Interfaces are loaned in the order of the configuration lists.
  const std::size_t nj = joints_.size();
  for (std::size_t i = 0; i < nj; ++i) {
    joints_[i].cmd = i;
    joints_[i].pos = 2 * i;
    joints_[i].vel = 2 * i + 1;
  }
  for (std::size_t i = 0; i < holds_.size(); ++i) {
    holds_[i].cmd = nj + i;
    holds_[i].pos = 2 * (nj + i);
    holds_[i].vel = 2 * (nj + i) + 1;
  }
  for (auto & j : joints_) {
    const auto & sp = state_interfaces_[j.pos];
    const auto & sv = state_interfaces_[j.vel];
    if (sp.get_name() != j.name + "/position" || sv.get_name() != j.name + "/velocity") {
      RCLCPP_ERROR(get_node()->get_logger(), "unexpected interface order at %s", j.name.c_str());
      return CallbackReturn::ERROR;
    }
    j.q0 = j.sign * sp.get_value() * 180.0 / kPi;
    j.prev_v = j.sign * sv.get_value() * 180.0 / kPi;
    j.acc = 0.0;
    j.drive.reset();
  }
  t_ = 0.0;
  ref_t_ = 0.0;
  trial_active_ = trial_armed_ = false;
  apply_settings(idle_settings_);
  return CallbackReturn::SUCCESS;
}

CallbackReturn DfsmController::on_deactivate(const rclcpp_lifecycle::State &)
{
  for (auto & c : command_interfaces_) {c.set_value(0.0);}
  // Drop old requests here, not in on_activate: a request can arrive between configure and
  // activate, and must still start its trial.
  request_buffer_.reset();
  return CallbackReturn::SUCCESS;
}

controller_interface::return_type DfsmController::update(const rclcpp::Time &,
  const rclcpp::Duration &)
{
  // ---- trial requests: start at the next cycle boundary after the startup blend ----
  auto * req = request_buffer_.readFromRT();
  if (req && req->valid) {
    trial_ = *req;
    req->valid = false;
    trial_armed_ = true;
    trial_active_ = false;
  }
  const double cycle_pos = std::fmod(ref_t_, period_);
  if (trial_armed_ && t_ >= startup_ && (cycle_pos < 0.5 * dt_ || period_ - cycle_pos < 0.5 * dt_)) {
    trial_armed_ = false;
    trial_active_ = true;
    trial_t_ = 0.0;
    rng_.seed(static_cast<std::uint64_t>(trial_.seed));
    load_ = LoadSchedule::preset(trial_.load);
    if (trial_.has_ranges) {ranges_ = trial_.ranges;}
    apply_settings(trial_.settings);
    for (auto & j : joints_) {j.metrics.reset();}
  }
  const bool noisy = trial_active_ && trial_.seed > 0;

  for (auto & j : joints_) {
    const double q = j.sign * state_interfaces_[j.pos].get_value() * 180.0 / kPi;
    const double v = j.sign * state_interfaces_[j.vel].get_value() * 180.0 / kPi;
    const double raw_acc = (v - j.prev_v) / dt_;
    j.prev_v = v;
    j.acc = acc_decay_ * j.acc + (1.0 - acc_decay_) * raw_acc;

    const auto & coeff = reference_[j.type];
    auto r = fourier(coeff, period_, ref_t_ + j.phase * period_);
    r = blend(j.q0, r, t_, startup_);

    std::array<double, 3> x{q, v, j.acc};
    if (noisy) {
      for (int i = 0; i < 3; ++i) {x[i] += noise_std_[i] * normal_(rng_);}
    }
    const double e = r[0] - x[0], de = r[1] - x[1], dde = r[2] - x[2];
    const double s = dde + lambda2_ * de + lambda1_ * e;
    const auto kp = j.scheduler(s, e);
    const auto out = sliding_mode(j.model, r, x, kp[0], kp[1], lambda1_, lambda2_);
    const double applied = std::max(-vlim_, std::min(vlim_, out.u));
    const double w = trial_active_ ? load_(trial_t_, v) : 0.0;
    const double torque = j.drive.step(applied + w);
    command_interfaces_[j.cmd].set_value(j.sign * torque);

    j.u = applied;
    j.k = kp[0];
    j.phi = kp[1];
    j.r = r[0];
    j.q = q;
    if (trial_active_) {j.metrics.add(r[0] - q, applied, out.u, vlim_, s / kp[1]);}
  }
  for (auto & h : holds_) {
    const double p = state_interfaces_[h.pos].get_value();
    const double v = state_interfaces_[h.vel].get_value();
    command_interfaces_[h.cmd].set_value(-hold_kp_ * p - hold_kd_ * v);
  }

  if (++tick_ >= decimation_) {
    tick_ = 0;
    if (state_pub_->trylock()) {
      auto & d = state_pub_->msg_.data;
      d.assign({t_, trial_active_ ? trial_t_ : -1.0});
      for (const auto & j : joints_) {d.insert(d.end(), {j.r, j.q, j.u, j.k, j.phi});}
      state_pub_->unlockAndPublish();
    }
  }

  t_ += dt_;
  if (t_ > startup_) {ref_t_ += dt_;}
  if (trial_active_) {
    trial_t_ += dt_;
    if (trial_t_ >= trial_duration_ - 0.5 * dt_) {
      trial_active_ = false;
      apply_settings(idle_settings_);
      pending_result_.assign({trial_.id});
      for (const auto & j : joints_) {
        pending_result_.insert(pending_result_.end(), {j.metrics.rmse(),
            j.metrics.tv_per_s(dt_), j.metrics.peak, j.metrics.sat_pct(), j.metrics.outer_pct()});
      }
    }
  }
  // A result is never dropped: retry on the next cycles if the publisher is busy.
  if (!pending_result_.empty() && result_pub_->trylock()) {
    result_pub_->msg_.data = pending_result_;
    pending_result_.clear();
    result_pub_->unlockAndPublish();
  }
  return controller_interface::return_type::OK;
}

}  // namespace lle_dfsm

PLUGINLIB_EXPORT_CLASS(lle_dfsm::DfsmController, controller_interface::ControllerInterface)
