// Dual fuzzy sliding-mode (DFSM) control law of the paper "Bayesian range selection for dual
// fuzzy sliding-mode control of a lower-limb rehabilitation exoskeleton", ROS-independent.
//
// Units follow the paper: angle in deg, time in s, command in V, layer thickness in deg/s^2.
// The same equations are implemented in Python (lle_dfsm/fuzzy.py, simulation.py); the unit
// test checks this header against the Python results.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

namespace lle_dfsm
{

constexpr double kPi = 3.14159265358979323846;

inline double sat(double z) { return std::max(-1.0, std::min(1.0, z)); }

// ---------------------------------------------------------------------------------------------
// Type-1 Mamdani systems (Tables 3 and 4, Equation 12).
// ---------------------------------------------------------------------------------------------
using RuleTable = std::array<std::array<int, 5>, 5>;  // [signal NL..PL][derivative NL..PL] -> VL..VH

// Table 3: gain kappa from the scaled sliding variable and its filtered derivative.
inline const RuleTable & gain_rules()
{
  static const RuleTable t{{{4, 4, 3, 2, 1}, {4, 3, 2, 1, 2}, {3, 2, 0, 2, 3}, {2, 1, 2, 3, 4},
    {1, 2, 3, 4, 4}}};
  return t;
}

// Table 4: narrowing rules for the thickness rho from the scaled error and its derivative.
inline const RuleTable & layer_rules()
{
  static const RuleTable t{{{0, 0, 0, 1, 1}, {1, 1, 1, 2, 2}, {2, 3, 4, 3, 2}, {2, 2, 1, 1, 1},
    {1, 1, 0, 0, 0}}};
  return t;
}

// Grades of NL, NM, ZE, PM, PL: max(0, 1 - 2|x - c|), c = -1, -0.5, 0, 0.5, 1, x clipped to [-1, 1].
inline std::array<double, 5> input_grades(double x)
{
  x = sat(x);
  std::array<double, 5> g{};
  for (int i = 0; i < 5; ++i) {
    g[i] = std::max(0.0, 1.0 - std::abs(2.0 * x - (i - 2)));
  }
  return g;
}

// Min inference, max aggregation, centroid by the trapezoidal rule on 101 points of [0, 1].
inline double mamdani(double u, double v, const RuleTable & rules)
{
  const auto a = input_grades(u);
  const auto b = input_grades(v);
  std::array<double, 5> height{};
  for (int i = 0; i < 5; ++i) {
    for (int j = 0; j < 5; ++j) {
      const int m = rules[i][j];
      height[m] = std::max(height[m], std::min(a[i], b[j]));
    }
  }
  double num = 0.0, den = 0.0;
  for (int n = 0; n <= 100; ++n) {
    const double y = n / 100.0;
    double agg = 0.0;
    for (int m = 0; m < 5; ++m) {
      if (height[m] > 0.0) {
        const double grade = std::max(0.0, 1.0 - std::abs(m - 4.0 * y));
        agg = std::max(agg, std::min(height[m], grade));
      }
    }
    const double w = (n == 0 || n == 100) ? 0.5 : 1.0;
    num += w * y * agg;
    den += w * agg;
  }
  return den > 0.0 ? num / den : 0.5;
}

struct Ranges
{
  double k_min{4.625}, k_max{8.0}, phi_min{200.0}, phi_max{425.0};
};

// Online scheduling of k_u and phi within the ranges from the Bayesian search (Equations 8-11).
// A NaN fixed value schedules that parameter; a finite one holds it (gain-only, layer-only and
// fixed controllers of the paper).
class DualScheduler
{
public:
  DualScheduler() = default;
  DualScheduler(const Ranges & r, double fixed_gain, double fixed_layer, double dt = 0.001,
    double bandwidth = 50.0)
  : r_(r), fixed_gain_(fixed_gain), fixed_layer_(fixed_layer), dt_(dt), bw_(bandwidth) {}

  void reset() { started_ = false; }

  bool gain_scheduled() const { return std::isnan(fixed_gain_); }
  bool layer_scheduled() const { return std::isnan(fixed_layer_); }

  // Returns {k_u, phi} for sliding variable s (deg/s^2) and angle error e (deg).
  std::array<double, 2> operator()(double s, double e)
  {
    if (!started_) {
      s_hat_ = s;
      e_hat_ = e;
      started_ = true;
    }
    const double ds = bw_ * (s - s_hat_);
    const double de = bw_ * (e - e_hat_);
    s_hat_ += dt_ * ds;
    e_hat_ += dt_ * de;
    double k = fixed_gain_, phi = fixed_layer_;
    if (gain_scheduled()) {
      k = r_.k_min + (r_.k_max - r_.k_min) * mamdani(0.0512 * s, 2.56e-5 * ds, gain_rules());
    }
    if (layer_scheduled()) {
      phi = r_.phi_min + (r_.phi_max - r_.phi_min) * mamdani(50.0 * e, 0.05 * de, layer_rules());
    }
    return {k, phi};
  }

private:
  Ranges r_{};
  double fixed_gain_{NAN}, fixed_layer_{NAN};
  double dt_{0.001}, bw_{50.0};
  bool started_{false};
  double s_hat_{0.0}, e_hat_{0.0};
};

// ---------------------------------------------------------------------------------------------
// Joint model b / (a3 s^3 + a2 s^2 + a1 s + a0), deg/V, and the sliding-mode law (Eqs. 3-5).
// ---------------------------------------------------------------------------------------------
struct JointModel
{
  double b{26.459}, a3{0.002}, a2{0.237}, a1{1.607}, a0{4.661};

  static JointModel from_vector(const std::vector<double> & c)
  {
    if (c.size() != 5 || c[0] <= 0.0 || c[1] <= 0.0) {
      throw std::invalid_argument("model needs [b, a3, a2, a1, a0] with b > 0 and a3 > 0");
    }
    return {c[0], c[1], c[2], c[3], c[4]};
  }
  double beta() const { return b / a3; }
};

struct SlidingOutput
{
  double s, h, u;
};

// r = (r, r', r'', r'''), x = measured (q, q', q'').
inline SlidingOutput sliding_mode(const JointModel & m, const std::array<double, 4> & r,
  const std::array<double, 3> & x, double k, double phi, double lambda1 = 625.0,
  double lambda2 = 50.0)
{
  const double e = r[0] - x[0], de = r[1] - x[1], dde = r[2] - x[2];
  const double s = dde + lambda2 * de + lambda1 * e;
  const double h = r[3] + (m.a2 * x[2] + m.a1 * x[1] + m.a0 * x[0]) / m.a3 + lambda2 * dde +
    lambda1 * de;
  return {s, h, h / m.beta() + k * sat(s / phi)};
}

// ---------------------------------------------------------------------------------------------
// Reference trajectories
// ---------------------------------------------------------------------------------------------
// c0 + sum_h c_{2h-1} cos(h w t) + c_{2h} sin(h w t), w = 2 pi / period, with three derivatives.
inline std::array<double, 4> fourier(const std::vector<double> & c, double period, double t)
{
  std::array<double, 4> r{c.empty() ? 0.0 : c[0], 0.0, 0.0, 0.0};
  const std::size_t harmonics = c.size() > 0 ? (c.size() - 1) / 2 : 0;
  for (std::size_t h = 1; h <= harmonics; ++h) {
    const double w = 2.0 * kPi * h / period;
    const double a = c[2 * h - 1], b = c[2 * h];
    const double cs = std::cos(w * t), sn = std::sin(w * t);
    r[0] += a * cs + b * sn;
    r[1] += w * (-a * sn + b * cs);
    r[2] += w * w * (-a * cs - b * sn);
    r[3] += w * w * w * (a * sn - b * cs);
  }
  return r;
}

// Quintic blend from a held angle q0 into a moving reference over [0, T]; returns the blended
// angle and its three exact derivatives.
inline std::array<double, 4> blend(double q0, const std::array<double, 4> & r, double t,
  double T)
{
  if (t >= T) {
    return r;
  }
  const double x = std::max(0.0, t / T);
  const double s0 = x * x * x * (10 - 15 * x + 6 * x * x);
  const double s1 = 30 * x * x * (1 - x) * (1 - x) / T;
  const double s2 = 60 * x * (1 - 3 * x + 2 * x * x) / (T * T);
  const double s3 = 60 * (1 - 6 * x + 6 * x * x) / (T * T * T);
  const double d = r[0] - q0;
  return {q0 + s0 * d, s1 * d + s0 * r[1], s2 * d + 2 * s1 * r[1] + s0 * r[2],
    s3 * d + 3 * s2 * r[1] + 3 * s1 * r[2] + s0 * r[3]};
}

// ---------------------------------------------------------------------------------------------
// Load schedule of Equation (17), in volts, added after the voltage limit.
// ---------------------------------------------------------------------------------------------
struct LoadSchedule
{
  double c{0.0}, v0{0.0}, step_on{0.0}, step_off{0.0}, osc_on{0.0}, osc_off{0.0}, f{0.0};

  // 0 = none, 1 = training, 2 = evaluation.
  static LoadSchedule preset(int code)
  {
    if (code == 1) {return {0.010, 20.0, 6.0, 8.0, 12.0, 16.0, 5.0};}
    if (code == 2) {return {0.015, 15.0, 4.0, 7.0, 10.0, 15.0, 6.0};}
    return {};
  }

  // t: time since the trial started, v: true joint velocity (deg/s).
  double operator()(double t, double v) const
  {
    double w = 0.0;
    if (t >= step_on && t < step_off) {w += 0.8;}
    if (t >= osc_on && t < osc_off) {w += 0.3 * std::sin(2.0 * kPi * f * t);}
    if (v != 0.0) {w -= c * (v > 0 ? 1.0 : -1.0) * std::max(0.0, std::abs(v) - v0);}
    return w;
  }
};

// ---------------------------------------------------------------------------------------------
// Current-mode drive for Gazebo: torque follows kt_v * u through a first-order lag
// tau' = wc (kt_v u - tau), discretized exactly over one sample. With a rigid joint
// J q'' + B q' + K q = tau this gives the third-order model of the paper:
//   q/u = kt_v / [(J/wc) s^3 + (J + B/wc) s^2 + (B + K/wc) s + K]   (rad/V, x 180/pi for deg)
// ---------------------------------------------------------------------------------------------
class CurrentDrive
{
public:
  CurrentDrive() = default;
  CurrentDrive(double torque_per_volt, double bandwidth, double dt)
  : ktv_(torque_per_volt), decay_(std::exp(-bandwidth * dt)) {}

  void reset(double torque = 0.0) { tau_ = torque; }
  double torque() const { return tau_; }
  // Advance over one sample with the held command u (V); returns the torque to apply.
  double step(double u)
  {
    tau_ = decay_ * tau_ + (1.0 - decay_) * ktv_ * u;
    return tau_;
  }

private:
  double ktv_{1.0}, decay_{0.0}, tau_{0.0};
};

inline JointModel drive_model(double torque_per_volt, double bandwidth, double inertia,
  double damping, double stiffness)
{
  return {torque_per_volt * 180.0 / kPi, inertia / bandwidth, inertia + damping / bandwidth,
    damping + stiffness / bandwidth, stiffness};
}

// ---------------------------------------------------------------------------------------------
// Trial metrics of Equation (18)
// ---------------------------------------------------------------------------------------------
struct TrialMetrics
{
  long n{0};
  double sse{0.0}, tv{0.0}, peak{0.0}, prev{0.0};
  long clipped{0}, outer{0};

  void reset() { *this = TrialMetrics{}; }
  void add(double err, double applied, double command, double limit, double ratio)
  {
    sse += err * err;
    peak = std::max(peak, std::abs(err));
    if (n > 0) {tv += std::abs(applied - prev);}
    prev = applied;
    clipped += std::abs(command) >= limit;
    outer += std::abs(ratio) >= 1.0;
    ++n;
  }
  double rmse() const { return n ? std::sqrt(sse / n) : 0.0; }
  double tv_per_s(double dt) const { return n ? tv / (n * dt) : 0.0; }
  double sat_pct() const { return n ? 100.0 * clipped / n : 0.0; }
  double outer_pct() const { return n ? 100.0 * outer / n : 0.0; }
};

}  // namespace lle_dfsm
