#pragma once

#include "fs150_native_flight_model.hpp"

#include <Eigen/Cholesky>
#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <vector>

namespace xgc_lightweight {

struct RigidBodyParameters {
  // Single-authority calibrated FS-150 physical defaults (P_rec_iso).
  // Mass, COM, rotor positions, moment ratio, motor channel scaling, and FCU
  // overrides remain sourced from the pinned FS150 native asset header.
  static constexpr double kCalibratedThrustCoefficient = 3.591736767485822e-6;
  static constexpr double kCalibratedMotorTauUp = 0.012;
  static constexpr double kCalibratedMotorTauDown = 0.020;
  static constexpr std::array<double, 3> kCalibratedInertiaScale{0.82, 0.68, 0.75};
  static constexpr std::array<double, 3> kCalibratedLinearDrag{0.55, 0.55, 0.30};

  double mass{fs150_native_asset::mass};
  Eigen::Matrix3d inertia{Eigen::Matrix3d::Zero()};
  std::array<Eigen::Vector3d, 4> rotor_position{};
  Eigen::Vector4d rotor_yaw_sign{Eigen::Vector4d::Zero()};
  double thrust_coefficient{kCalibratedThrustCoefficient};
  double moment_ratio{fs150_native_asset::rotors[0].moment_constant};
  double motor_tau_up{kCalibratedMotorTauUp};
  double motor_tau_down{kCalibratedMotorTauDown};
  double max_rotor_speed{fs150_native_asset::rotors[0].max_rot_velocity};
  double gravity{9.8066}; // SI gravity magnitude, not a machine calibration
  Eigen::Vector3d body_origin_to_com{Eigen::Vector3d::Zero()};
  Eigen::Vector3d linear_drag{kCalibratedLinearDrag[0], kCalibratedLinearDrag[1],
                              kCalibratedLinearDrag[2]}; // body FLU, 1/s

  RigidBodyParameters() {
    const auto &base_rotor = fs150_native_asset::rotors[0];
    for (int i = 0; i < 3; ++i) {
      body_origin_to_com[i] = fs150_native_asset::center_of_mass[i];
      for (int j = 0; j < 3; ++j)
        inertia(i, j) = fs150_native_asset::inertia[i][j] *
                        std::sqrt(kCalibratedInertiaScale[i] * kCalibratedInertiaScale[j]);
    }
    for (int i = 0; i < 4; ++i) {
      const auto &rotor = fs150_native_asset::rotors[i];
      for (int j = 0; j < 3; ++j) rotor_position[i][j] = rotor.position[j];
      rotor_yaw_sign[i] = rotor.reaction_torque_sign;
      if (rotor.motor_number != i || rotor.kf != base_rotor.kf ||
          rotor.moment_constant != base_rotor.moment_constant ||
          rotor.tau_up != base_rotor.tau_up ||
          rotor.tau_down != base_rotor.tau_down ||
          rotor.max_rot_velocity != base_rotor.max_rot_velocity)
        throw std::invalid_argument("FS150 asset needs homogeneous motor physics");
    }
  }

  bool operator==(const RigidBodyParameters &o) const {
    if (mass != o.mass || thrust_coefficient != o.thrust_coefficient ||
        moment_ratio != o.moment_ratio || motor_tau_up != o.motor_tau_up ||
        motor_tau_down != o.motor_tau_down || max_rotor_speed != o.max_rotor_speed ||
        gravity != o.gravity || inertia != o.inertia ||
        rotor_yaw_sign != o.rotor_yaw_sign ||
        body_origin_to_com != o.body_origin_to_com ||
        linear_drag != o.linear_drag)
      return false;
    for (int i = 0; i < 4; ++i)
      if (rotor_position[i] != o.rotor_position[i])
        return false;
    return true;
  }
};

// Provenance (paths relative to devops/products/ros1/simulator/gazebo-sim):
// fs150-sitl/scripts/render_fs150_indoor_sdf.py and
// fs150-sitl/models/fs150/iris.sdf.
// Base: .275 kg, J = Iris J*(.275/1.5)*.35; IMU: .015 kg, J=1e-5 I.
// Four .005 kg rotors: J=diag(9.75e-7,.000273104,.000274004)*.35,
// at the stated base-frame offsets. Parallel-axis aggregation about the
// total COM gives the inertia above (off-diagonals cancel), using stored SDF
// base inertia (.00186885417,.00186885417,.00354360417), rounded from scaling.
// GazeboMotorModel uses body yaw torque -turning_direction*force*momentConstant
// with CCW=+1, CW=-1: rotor 0/1 CCW therefore have NEGATIVE reaction torque.
// Verified against PX4 v1.12.0's Tools/sitl_gazebo gitlink
// 822050a7ab6fd87972e59f16312f451bce217a56, include/gazebo_motor_model.h:43-44
// and src/gazebo_motor_model.cpp:243-246 (PX4/PX4-SITL_gazebo on GitHub).
// This is the renderer's Iris-equivalent model, NOT real-airframe calibration.
// Rotor spin gyroscopic effects, air drag, rolling moments, wind and contacts
// are deliberately absent. The FCU wrapper owns ground/contact behaviour.
inline const RigidBodyParameters &fs150EquivalentParameters() {
  static const RigidBodyParameters value{};
  return value;
}

namespace detail {
struct PreparedRigidPlant {
  RigidBodyParameters params;
  Eigen::Matrix3d inverse_inertia{Eigen::Matrix3d::Zero()};
  double expm1_up_1ms{0.0};
  double expm1_up_2ms{0.0};
  double expm1_down_1ms{0.0};
  double expm1_down_2ms{0.0};
  std::array<Eigen::Vector3d, 4> support_levers{};
  double max_support_lever{0.0};
};

inline void validate_rigid_parameters(const RigidBodyParameters &p) {
  const auto positive = [](double x) { return std::isfinite(x) && x > 0.0; };
  if (!positive(p.mass) || !positive(p.thrust_coefficient) ||
      !positive(p.motor_tau_up) || !positive(p.motor_tau_down) ||
      !positive(p.max_rotor_speed) || !std::isfinite(p.gravity) ||
      p.gravity < 0.0 || !std::isfinite(p.moment_ratio) || p.moment_ratio < 0.0 ||
      !p.inertia.allFinite() || !p.body_origin_to_com.allFinite() ||
      !p.rotor_yaw_sign.allFinite() || !p.linear_drag.allFinite() ||
      (p.linear_drag.array() < 0.0).any())
    throw std::invalid_argument("invalid rigid-body parameters");
  if (!p.inertia.isApprox(p.inertia.transpose(), 1e-12) ||
      Eigen::LLT<Eigen::Matrix3d>(p.inertia).info() != Eigen::Success)
    throw std::invalid_argument("inertia must be symmetric positive definite");
  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(p.inertia, Eigen::EigenvaluesOnly);
  if (eig.info() != Eigen::Success)
    throw std::invalid_argument("inertia eigendecomposition failed");
  const auto &evals = eig.eigenvalues();
  if (!(evals(0) > 0.0) || !(evals(0) + evals(1) > evals(2)))
    throw std::invalid_argument("inertia violates rigid-body triangle inequality");
  for (int i = 0; i < 4; ++i)
    if (!p.rotor_position[i].allFinite() || std::abs(p.rotor_yaw_sign[i]) != 1.0)
      throw std::invalid_argument("invalid rotor position or reaction sign");
  const double max_force = p.thrust_coefficient * p.max_rotor_speed *
                           p.max_rotor_speed;
  if (!std::isfinite(max_force) || !std::isfinite(4.0 * max_force / p.mass))
    throw std::invalid_argument("unrepresentable rotor thrust");
}

inline PreparedRigidPlant makePreparedPlant(const RigidBodyParameters &p) {
  validate_rigid_parameters(p);
  PreparedRigidPlant out;
  out.params = p;
  out.inverse_inertia = p.inertia.llt().solve(Eigen::Matrix3d::Identity());
  if (!out.inverse_inertia.allFinite())
    throw std::invalid_argument("inertia inverse is not representable");
  out.expm1_up_1ms = std::expm1(-0.001 / p.motor_tau_up);
  out.expm1_up_2ms = std::expm1(-0.002 / p.motor_tau_up);
  out.expm1_down_1ms = std::expm1(-0.001 / p.motor_tau_down);
  out.expm1_down_2ms = std::expm1(-0.002 / p.motor_tau_down);
  for (int i = 0; i < 4; ++i) {
    const double sx = (i & 1) ? 0.5 : -0.5;
    const double sy = (i & 2) ? 0.5 : -0.5;
    out.support_levers[i] =
        Eigen::Vector3d(sx * 0.47, sy * 0.47, -0.033) - p.body_origin_to_com;
    out.max_support_lever = std::max(out.max_support_lever, out.support_levers[i].norm());
  }
  return out;
}

inline const PreparedRigidPlant &canonicalPreparedFs150() {
  static const PreparedRigidPlant value = makePreparedPlant(fs150EquivalentParameters());
  return value;
}
} // namespace detail

struct RigidBodyState {
  Eigen::Vector3d position{Eigen::Vector3d::Zero()}; // COM, world ENU, m
  Eigen::Vector3d velocity{Eigen::Vector3d::Zero()}; // COM, world ENU, m/s
  Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()}; // FLU->ENU
  Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()}; // body, rad/s
  Eigen::Vector4d rotor_speed{Eigen::Vector4d::Zero()}; // nonnegative rad/s
};

// World-owned columns. Standalone numerical fixtures retain local storage;
// a bound model has no private physical state. Dense moves rebind its index.
struct BodyColumns {
  std::vector<Eigen::Vector3d> position, velocity, angular_velocity;
  std::vector<Eigen::Quaterniond> orientation;
  std::vector<Eigen::Vector4d> rotor_speed;
  size_t append(const RigidBodyState &s) {
    const auto i = position.size();
    position.push_back(s.position); velocity.push_back(s.velocity);
    orientation.push_back(s.orientation); angular_velocity.push_back(s.angular_velocity);
    rotor_speed.push_back(s.rotor_speed); return i;
  }
  RigidBodyState get(size_t i) const {
    return {position[i], velocity[i], orientation[i], angular_velocity[i], rotor_speed[i]};
  }
  void set(size_t i, const RigidBodyState &s) {
    position[i]=s.position; velocity[i]=s.velocity; orientation[i]=s.orientation;
    angular_velocity[i]=s.angular_velocity; rotor_speed[i]=s.rotor_speed;
  }
  void erase(size_t i) {
    set(i, get(position.size()-1));
    position.pop_back(); velocity.pop_back(); orientation.pop_back();
    angular_velocity.pop_back(); rotor_speed.pop_back();
  }
};

// Pure 6DoF plant. A command holds target rotor speeds for dt; attitude evolves
// ONLY through torque and qdot = .5*q*(0,omega_body). Motors follow their exact
// first-order response, sampled at every RK4 stage. Rigid-body state uses RK4
// with substeps <=2 ms (and <=.1 rad of rotation at the initial angular rate).
class RigidBodyModel {
public:
  struct EndpointAccelerations {
    Eigen::Vector3d com_world{Eigen::Vector3d::Zero()};
    Eigen::Vector3d angular_body{Eigen::Vector3d::Zero()};
    Eigen::Vector3d base_world{Eigen::Vector3d::Zero()};
  };

  explicit RigidBodyModel(
      const Eigen::Vector3d &initial_base_position, double yaw = 0.0,
      const RigidBodyParameters &params = fs150EquivalentParameters()) {
    if (&params == &fs150EquivalentParameters() ||
        params == fs150EquivalentParameters()) {
      prepared_ = &detail::canonicalPreparedFs150();
    } else {
      custom_prepared_ = std::make_shared<const detail::PreparedRigidPlant>(
          detail::makePreparedPlant(params));
      prepared_ = custom_prepared_.get();
    }
    if (!initial_base_position.allFinite() || !std::isfinite(yaw))
      throw std::invalid_argument("nonfinite initial rigid-body pose");
    const auto &p = parameters();
    auto &state_ = *local_;
    state_.orientation = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ());
    state_.position = initial_base_position +
                      state_.orientation * p.body_origin_to_com;
    if (!state_.position.allFinite())
      throw std::invalid_argument("overflow in initial COM position");
  }

  RigidBodyState state() const { return columns_ ? columns_->get(index_) : *local_; }
  const Eigen::Vector3d &com_position() const {
    return columns_ ? columns_->position[index_] : local_->position;
  }
  const Eigen::Vector3d &com_velocity() const {
    return columns_ ? columns_->velocity[index_] : local_->velocity;
  }
  const Eigen::Quaterniond &orientation_ref() const {
    return columns_ ? columns_->orientation[index_] : local_->orientation;
  }
  const Eigen::Vector3d &angular_velocity_ref() const {
    return columns_ ? columns_->angular_velocity[index_] : local_->angular_velocity;
  }
  const Eigen::Vector4d &rotor_speed_ref() const {
    return columns_ ? columns_->rotor_speed[index_] : local_->rotor_speed;
  }
  void bind(BodyColumns &columns, size_t index) {
    const auto s = state(); columns_ = &columns; index_ = index;
    columns_->set(index_, s); local_.reset();
  }
  void rebind(size_t index) { index_ = index; }
  void assign_state(const RigidBodyState &s) {
    if (columns_) columns_->set(index_, s); else local_ = s;
  }
  const RigidBodyParameters &parameters() const { return prepared_->params; }
  const Eigen::Matrix3d &inverse_inertia() const { return prepared_->inverse_inertia; }
  const std::array<Eigen::Vector3d, 4> &support_levers() const {
    return prepared_->support_levers;
  }
  double max_support_lever() const { return prepared_->max_support_lever; }

  // Controlled initialization/reset entry. Validates before mutation and
  // normalizes a finite nonzero quaternion; COM coordinates are not shifted.
  void set_state(const RigidBodyState &state) {
    validate_state(state);
    RigidBodyState next = state;
    next.orientation.normalize();
    assign_state(next);
  }

  // dt=0 is a validated no-op. Reject negative/nonfinite dt and pauses >.1 s;
  // callers catching up a longer elapsed time must supply bounded chunks.
  // Finite commands saturate to [0,max_rotor_speed]. Invalid input or numeric
  // overflow leaves the previous state intact (no partial step publication).
  // Limit each call to 10000 substeps so extreme finite rates cannot hang it.
  void step(const Eigen::Vector4d &target_rotor_speed, double dt) {
    if (!target_rotor_speed.allFinite() || !std::isfinite(dt) || dt < 0.0 ||
        dt > 0.1)
      throw std::invalid_argument("invalid rotor command or dt (expected [0,.1])");
    if (dt == 0.0)
      return;
    const auto &p = parameters();
    const Eigen::Vector4d target = target_rotor_speed.cwiseMax(0.0).cwiseMin(
        p.max_rotor_speed);
    RigidBodyState next = state();
    double remaining = dt;
    unsigned int substeps = 0;
    while (remaining > 0.0) {
      if (++substeps > 10000)
        throw std::overflow_error("rigid-body step exceeds substep budget");
      const double rate = next.angular_velocity.stableNorm();
      // An unresolvable extreme state must fail rather than loop forever.
      const double h = std::min({remaining, 0.002, 0.1 / std::max(1.0, rate)});
      if (!std::isfinite(h) || h <= 0.0 || remaining - h == remaining)
        throw std::overflow_error("rigid-body step cannot resolve angular rate");
      rk4(next, target, h);
      validate_state(next);
      remaining = h == remaining ? 0.0 : remaining - h;
    }
    assign_state(next);
  }

  EndpointAccelerations endpoint_accelerations() const {
    const auto &p = parameters();
    const auto &ori = orientation_ref();
    const auto &w = angular_velocity_ref();
    const auto &rotors = rotor_speed_ref();
    const Eigen::Vector4d f = p.thrust_coefficient * rotors.array().square().matrix();
    const Eigen::Quaterniond qn = ori.normalized();
    const Eigen::Vector3d lin = linear_acceleration_world(qn, com_velocity(), f);
    const Eigen::Vector3d ang = angular_acceleration_from_forces(f, w);
    const Eigen::Vector3d &r = p.body_origin_to_com;
    const Eigen::Vector3d base =
        lin - ori * (ang.cross(r) + w.cross(w.cross(r)));
    return {lin, ang, base};
  }

  // Instantaneous endpoint accelerations, including gravity in world ENU.
  Eigen::Vector3d acceleration_world() const {
    return endpoint_accelerations().com_world;
  }
  Eigen::Vector3d angular_acceleration_body() const {
    return angular_acceleration_from_forces(forces_from(rotor_speed_ref()),
                                            angular_velocity_ref());
  }
  Eigen::Vector3d base_position() const {
    return com_position() - orientation_ref() * parameters().body_origin_to_com;
  }
  Eigen::Vector3d base_velocity() const {
    return com_velocity() - orientation_ref() *
        angular_velocity_ref().cross(parameters().body_origin_to_com);
  }
  Eigen::Vector3d base_acceleration() const {
    return endpoint_accelerations().base_world;
  }

private:
  void validate_state(const RigidBodyState &s) const {
    const double qnorm = s.orientation.norm();
    const double max_w = parameters().max_rotor_speed;
    if (!s.position.allFinite() || !s.velocity.allFinite() ||
        !s.orientation.coeffs().allFinite() || !std::isfinite(qnorm) ||
        qnorm < 1e-12 || !s.angular_velocity.allFinite() ||
        !s.rotor_speed.allFinite() || (s.rotor_speed.array() < 0.0).any() ||
        (s.rotor_speed.array() > max_w).any())
      throw std::invalid_argument("invalid rigid-body state");
  }

  Eigen::Vector4d motor_at(const Eigen::Vector4d &initial,
                         const Eigen::Vector4d &target, double t) const {
    Eigen::Vector4d speed;
    const auto &p = parameters();
    std::optional<double> response_up, response_down;
    if (t == 0.001) {
      response_up = prepared_->expm1_up_1ms;
      response_down = prepared_->expm1_down_1ms;
    } else if (t == 0.002) {
      response_up = prepared_->expm1_up_2ms;
      response_down = prepared_->expm1_down_2ms;
    }
    for (int i = 0; i < 4; ++i) {
      const bool increasing = target[i] > initial[i];
      const double tau = increasing ? p.motor_tau_up : p.motor_tau_down;
      auto &response = increasing ? response_up : response_down;
      if (!response)
        response = std::expm1(-t / tau);
      // expm1 avoids cancellation for tiny dt. This is a convex interpolation.
      speed[i] = initial[i] + (target[i] - initial[i]) * (-*response);
      speed[i] = std::clamp(speed[i], 0.0, p.max_rotor_speed);
    }
    return speed;
  }

  Eigen::Vector4d forces_from(const Eigen::Vector4d &rotor_speed) const {
    return parameters().thrust_coefficient * rotor_speed.array().square().matrix();
  }
  Eigen::Vector3d angular_acceleration_from_forces(
      const Eigen::Vector4d &f, const Eigen::Vector3d &w) const {
    const auto &p = parameters();
    Eigen::Vector3d torque = Eigen::Vector3d::Zero();
    for (int i = 0; i < 4; ++i) {
      torque.x() += p.rotor_position[i].y() * f[i];
      torque.y() -= p.rotor_position[i].x() * f[i];
      torque.z() += p.rotor_yaw_sign[i] * p.moment_ratio * f[i];
    }
    return prepared_->inverse_inertia * (torque - w.cross(p.inertia * w));
  }

  Eigen::Vector3d linear_acceleration_world(const Eigen::Quaterniond &qn,
                                            const Eigen::Vector3d &vel_world,
                                            const Eigen::Vector4d &f) const {
    const auto &p = parameters();
    const Eigen::Vector3d v_body = qn.conjugate() * vel_world;
    const Eigen::Vector3d drag_body = -p.linear_drag.cwiseProduct(v_body);
    return Eigen::Vector3d(0.0, 0.0, -p.gravity) +
           qn * (Eigen::Vector3d(0.0, 0.0, f.sum() / p.mass) + drag_body);
  }
  struct Derivative {
    Eigen::Vector3d position, velocity, angular_velocity;
    Eigen::Vector4d quaternion; // Eigen coefficient order x,y,z,w
  };
  Derivative derivative(const RigidBodyState &s) const {
    const Eigen::Vector4d f = forces_from(s.rotor_speed);
    const Eigen::Vector3d lin =
        linear_acceleration_world(s.orientation.normalized(), s.velocity, f);
    const Eigen::Vector3d ang =
        angular_acceleration_from_forces(f, s.angular_velocity);
    const Eigen::Quaterniond spin(0.0, s.angular_velocity.x(),
                                 s.angular_velocity.y(), s.angular_velocity.z());
    return {s.velocity, lin, ang, 0.5 * (s.orientation * spin).coeffs()};
  }
  static RigidBodyState stage(const RigidBodyState &s, const Derivative &d,
                             double t, const Eigen::Vector4d &motor) {
    RigidBodyState result = s;
    result.position += t * d.position;
    result.velocity += t * d.velocity;
    result.angular_velocity += t * d.angular_velocity;
    result.orientation.coeffs() += t * d.quaternion;
    result.rotor_speed = motor;
    return result;
  }
  void rk4(RigidBodyState &s, const Eigen::Vector4d &target, double h) const {
    const Eigen::Vector4d middle = motor_at(s.rotor_speed, target, 0.5 * h);
    const Eigen::Vector4d end = motor_at(s.rotor_speed, target, h);
    const Derivative k1 = derivative(s);
    const Derivative k2 = derivative(stage(s, k1, 0.5 * h, middle));
    const Derivative k3 = derivative(stage(s, k2, 0.5 * h, middle));
    const Derivative k4 = derivative(stage(s, k3, h, end));
    s.position += (h / 6.0) * (k1.position + 2.0 * k2.position +
                               2.0 * k3.position + k4.position);
    s.velocity += (h / 6.0) * (k1.velocity + 2.0 * k2.velocity +
                               2.0 * k3.velocity + k4.velocity);
    s.angular_velocity += (h / 6.0) *
        (k1.angular_velocity + 2.0 * k2.angular_velocity +
         2.0 * k3.angular_velocity + k4.angular_velocity);
    s.orientation.coeffs() += (h / 6.0) *
        (k1.quaternion + 2.0 * k2.quaternion + 2.0 * k3.quaternion + k4.quaternion);
    const double qnorm = s.orientation.norm();
    if (!std::isfinite(qnorm) || qnorm < 1e-12)
      throw std::overflow_error("rigid-body quaternion overflow");
    s.orientation.normalize();
    s.rotor_speed = end;
  }

  std::shared_ptr<const detail::PreparedRigidPlant> custom_prepared_;
  const detail::PreparedRigidPlant *prepared_{nullptr};
  std::optional<RigidBodyState> local_{RigidBodyState{}};
  BodyColumns *columns_{nullptr};
  size_t index_{0};
};

} // namespace xgc_lightweight
