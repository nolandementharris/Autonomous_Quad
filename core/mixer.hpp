#pragma once
/// @file core/mixer.hpp
/// @brief Motor mixing functions
///
/// Conventions (see docs/conventions.md):
///   Frames:      world = NED (x north, y east, z down)
///                body  = FRD (x forward, y right, z down)
///   Units:       SI (m, s, kg, N, rad)
///   Quaternions: Hamilton convention, stored (w, x, y, z).
///                A unit quaternion q rotates vectors body -> world.
///   Euler:       ZYX (yaw, then pitch, then roll), radians.
/// Dependencies: types.hpp, math.hpp, cmath, limits, array
/// Constraints: no heap allocation, no exceptions, no I/O, no clock access.

#include <array>
#include "core/types.hpp"

namespace quad {

// Per motor thrusts -> net body wrench
[[nodiscard]] Wrench allocate(const VehicleParams &params, const MotorCommands &cmds) noexcept;

// Inverse: body wrench -> per motor thrusts. Returns zero thrusts if the wrench is not achievable.
[[nodiscard]] MotorCommands mix(const VehicleParams &params, const Wrench &wrench) noexcept;

}  // namespace quad