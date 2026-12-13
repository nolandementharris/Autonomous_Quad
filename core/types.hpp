#pragma once
/// @file core/types.hpp
/// @brief Shared data types
///
/// Conventions (see docs/conventions.md):
///   Frames:      world = NED (x north, y east, z down)
///                body  = FRD (x forward, y right, z down)
///   Units:       SI (m, s, kg, N, rad)
///   Quaternions: Hamilton convention, stored (w, x, y, z).
///                A unit quaternion q rotates vectors body -> world.
///   Euler:       ZYX (yaw, then pitch, then roll), radians.
/// Dependencies: cmath, limits, array, math.hpp
/// Constraints: no heap allocation, no exceptions, no I/O, no clock access.

#include <cmath>
#include <limits>
#include <array>
#include "core/math.hpp"

namespace quad {

    inline constexpr double kGravity = 9.81;  ///< m/s^2

    struct VehicleParams {
        double mass = 1.0;                      // kg
        Vec3 inertia{0.01, 0.01, 0.02};      // kg m^2 (diagonal)
        double arm = 0.2;                      // m, center to motor
        double yaw_coeff = 0.01;               // m, reaction torque per unit thrust
        double max_motor_thrust = 5.0;          // N per motor
    };

    struct MotorGeometry { double x, y, spin; };
    inline std::array<MotorGeometry, 4> quadXGeometry(double arm) {
    double d = arm / std::sqrt(2.0);
    return {{{d, d, +1}, {-d, -d, +1}, {d, -d, -1}, {-d, d, -1}}};  // FR, RL, FL, RR, spin: +1=CCW, -1=CW
}

struct ImuSample { double time_stamp{0.0}; Vec3 gyro; Vec3 accel; bool valid{false}; };  // s, rad/s, m/s^2 (specific force, body)
struct BaroSample {  double time_stamp{0.0}; double pressure; bool valid{false}; };      // s, Pa
struct MagSample {  double time_stamp{0.0}; Vec3 mag; bool valid{false}; };      // s, T
struct GpsSample {  double time_stamp{0.0}; Vec3 gps_pos; Vec3 gps_vel; double speedAccuracy{0.0}; double fixType{0.0}; bool valid{false}; }; // s, NED m, m/s

struct StateEstimate {
    bool valid{false};
    Quat q;            // body -> NED
    Vec3 rates;        // body rates, bias-corrected (rad/s)
    Vec3 pos;  // m NED
    Vec3 vel;  // m/s NED
};

struct Setpoint {double roll{0}, pitch{0}, yaw{0}; Vec3 linear_vel{0, 0, 0}; Vec3 angular_vel{0, 0, 0}; Vec3 pos{0, 0, 0}; };  // rad, m/s, rad/s, m
struct Wrench { double thrust{0}; Vec3 torque; };  // total thrust (N), body torque (N m)
struct MotorCommands { std::array<double, 4> thrusts{0.0, 0.0, 0.0, 0.0}; };  // N thrust per motor 

}  // namespace quad