/// @file core/mixer.cpp
/// @brief Motor mixing functions
///
/// Conventions (see docs/conventions.md):
///   Frames:      world = NED (x north, y east, z down)
///                body  = FRD (x forward, y right, z down)
///   Units:       SI (m, s, kg, N, rad)
///   Motor order: FR, RL, FL, RR (front-right, rear-left, front-left, rear-right)
/// Dependencies: mixer.hpp, types.hpp, math.hpp
/// Constraints: no heap allocation, no exceptions, no I/O, no clock access.

#include "core/mixer.hpp"

namespace quad {

Wrench allocate(const VehicleParams &params, const MotorCommands &cmds) noexcept {
  // Compute the net wrench from the individual motor thrusts.
  // The order of the thrusts is FR, RL, FL, RR.
  const auto geom = quadXGeometry(params.arm);
  Wrench wrench;
  for (int i = 0; i < geom.size(); i++) {
    wrench.thrust += cmds.thrusts[i];
    wrench.torque.x += -geom[i].y * cmds.thrusts[i];  // roll
    wrench.torque.y +=  geom[i].x * cmds.thrusts[i];  // pitch
    wrench.torque.z += params.yaw_coeff * cmds.thrusts[i] * geom[i].spin;  // yaw
  }
  return wrench;
}

MotorCommands mix(const VehicleParams &params, const Wrench &wrench) noexcept {
  // Compute the individual motor thrusts from the desired net wrench.
  // The order of the thrusts is FR, RL, FL, RR.
  MotorCommands cmds;

  // Error check: if any component of the wrench is NaN or Inf, return zero 
  if (!isFinite(wrench.thrust) || !isFinite(wrench.torque)) {
    return cmds;
  }

  const auto geom = quadXGeometry(params.arm);
  double sum_roll{0.0}, sum_pitch{0.0}, sum_yaw{0.0};
  for (const auto& g : geom) {
    const double a_roll = -g.y;
    const double a_pitch = g.x;
    const double a_yaw = g.spin * params.yaw_coeff;
    sum_roll += a_roll * a_roll;
    sum_pitch += a_pitch * a_pitch;
    sum_yaw += a_yaw * a_yaw;
  }

  for (std::size_t i = 0; i < geom.size(); ++i) {
    const double thrust = wrench.thrust / 4.0
                        + (-geom[i].y) * wrench.torque.x / sum_roll
                        + geom[i].x * wrench.torque.y / sum_pitch
                        + (geom[i].spin * params.yaw_coeff) * wrench.torque.z / sum_yaw;
    cmds.thrusts[i] = clamp(thrust, 0.0, params.max_motor_thrust);
  }
  return cmds;
}
}// namespace quad