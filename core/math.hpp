#ifndef QUAD_CORE_MATH_HPP
#define QUAD_CORE_MATH_HPP

/// @file core/math.hpp
/// @brief Fixed-size vector and quaternion math for the flight core.
///
/// Conventions (see docs/conventions.md):
///   Frames:      world = NED (x north, y east, z down)
///                body  = FRD (x forward, y right, z down)
///   Units:       SI (m, s, kg, N, rad)
///   Quaternions: Hamilton convention, stored (w, x, y, z).
///                A unit quaternion q rotates vectors body -> world.
///   Euler:       ZYX (yaw, then pitch, then roll), radians.
/// Dependencies: standard library only.
/// Constraints: no heap allocation, no exceptions, no I/O, no clock access.

#include <cmath>
#include <limits>

namespace quad {

// ---------------------------------------------------------------- constants
inline constexpr double kPi = 3.14159265358979323846;  ///< pi
inline constexpr double kTwoPi = 2.0 * kPi;            ///< 2*pi
/// Gravity magnitude. The simulator and the estimator must both use this value.
inline constexpr double kGravity = 9.81;  ///< m/s^2

// -------------------------------------------------------------------- types
/// 3-component vector. The frame is not part of the type: name variables
/// accordingly (vel_ned, rate_body, ...).
struct Vec3 {
  double x{0.0};
  double y{0.0};
  double z{0.0};

  [[nodiscard]] static constexpr Vec3 zero() noexcept { return {0.0, 0.0, 0.0}; }
};

/// Euler angles, ZYX sequence. Ranges from toEuler(): roll and yaw in
/// [-pi, pi], pitch in [-pi/2, pi/2].
struct EulerAngles {
  double roll{0.0};   ///< rad, rotation about body X (phi)
  double pitch{0.0};  ///< rad, rotation about body Y (theta)
  double yaw{0.0};    ///< rad, rotation about body Z (psi)
};

/// Quaternion (Hamilton, w first). Functions that rotate vectors assume a
/// unit quaternion; call normalized() if in doubt.
struct Quat {
  double w{1.0};
  double x{0.0};
  double y{0.0};
  double z{0.0};

  [[nodiscard]] static constexpr Quat identity() noexcept { return {1.0, 0.0, 0.0, 0.0}; }
};

// ---------------------------------------------------------- scalar helpers
[[nodiscard]] constexpr double clamp(double val, double lo, double hi) noexcept {
  return (val < lo) ? lo : (val > hi) ? hi : val;
}
[[nodiscard]] constexpr double degToRad(double deg) noexcept { return deg * (kPi / 180.0); }
[[nodiscard]] constexpr double radToDeg(double rad) noexcept { return rad * (180.0 / kPi); }

/// Wrap an angle to [-pi, pi]. Use for yaw errors so +179 deg to -179 deg is a
/// 2 deg step, not 358 deg.
[[nodiscard]] inline double wrapPi(double angle_rad) noexcept {
  return std::remainder(angle_rad, kTwoPi);
}

[[nodiscard]] inline bool isFinite(double v) noexcept { return std::isfinite(v); }

// ------------------------------------------------------------ Vec3 algebra
[[nodiscard]] constexpr Vec3 operator+(Vec3 a, Vec3 b) noexcept {
  return Vec3{a.x + b.x, a.y + b.y, a.z + b.z};
}
[[nodiscard]] constexpr Vec3 operator-(Vec3 a, Vec3 b) noexcept {
  return Vec3{a.x - b.x, a.y - b.y, a.z - b.z};
}
[[nodiscard]] constexpr Vec3 operator-(Vec3 v) noexcept { return Vec3{-v.x, -v.y, -v.z}; }
[[nodiscard]] constexpr Vec3 operator*(double s, Vec3 v) noexcept {
  return Vec3{v.x * s, v.y * s, v.z * s};
}
[[nodiscard]] constexpr Vec3 operator*(Vec3 v, double s) noexcept { return s * v; }
[[nodiscard]] constexpr Vec3 operator/(Vec3 v, double s) noexcept {
  return Vec3{v.x / s, v.y / s, v.z / s};
}
constexpr Vec3& operator+=(Vec3& a, Vec3 b) noexcept { return a = a + b; }
constexpr Vec3& operator-=(Vec3& a, Vec3 b) noexcept { return a = a - b; }
constexpr Vec3& operator*=(Vec3& a, double s) noexcept { return a = a * s; }
constexpr Vec3& operator/=(Vec3& a, double s) noexcept { return a = a / s; }

[[nodiscard]] constexpr double dot(Vec3 a, Vec3 b) noexcept {
  return a.x * b.x + a.y * b.y + a.z * b.z;
}
[[nodiscard]] constexpr Vec3 cross(Vec3 a, Vec3 b) noexcept {
  return Vec3{a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}
[[nodiscard]] inline double norm(Vec3 v) noexcept { return std::sqrt(dot(v, v)); }

/// Unit vector in the direction of v. Returns the zero vector if |v| <= epsilon
/// (never NaN).
[[nodiscard]] inline Vec3 normalized(Vec3 v) noexcept {
  const double n = norm(v);
  if (n <= std::numeric_limits<double>::epsilon()) {
    return Vec3::zero();
  }
  return v * (1.0 / n);
}

[[nodiscard]] inline bool isFinite(Vec3 v) noexcept {
  return std::isfinite(v.x) && std::isfinite(v.y) && std::isfinite(v.z);
}

// ------------------------------------------------------- Quaternion algebra
/// Hamilton product. (a * b) applies b first, then a: rotate(a * b, v) ==
/// rotate(a, rotate(b, v)).
[[nodiscard]] constexpr Quat operator*(Quat a, Quat b) noexcept {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
          a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
          a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
/// Inverse rotation for a unit quaternion.
[[nodiscard]] constexpr Quat conjugate(Quat q) noexcept { return {q.w, -q.x, -q.y, -q.z}; }

[[nodiscard]] inline double norm(Quat q) noexcept {
  return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}
/// Unit quaternion. Returns identity if |q| <= epsilon (never NaN).
[[nodiscard]] inline Quat normalized(Quat q) noexcept {
  const double n = norm(q);
  if (n <= std::numeric_limits<double>::epsilon()) {
    return Quat::identity();
  }
  const double inv_n = 1.0 / n;
  return {q.w * inv_n, q.x * inv_n, q.y * inv_n, q.z * inv_n};
}
[[nodiscard]] inline bool isFinite(Quat q) noexcept {
  return std::isfinite(q.w) && std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z);
}

/// Rotate a vector from body frame to world frame. q must be a unit quaternion.
[[nodiscard]] constexpr Vec3 rotate(Quat q, Vec3 v) noexcept {
  const Vec3 u{q.x, q.y, q.z};
  const Vec3 t = 2.0 * cross(u, v);
  return v + (q.w * t) + cross(u, t);
}
/// Rotate a vector from world frame to body frame. q must be a unit quaternion.
[[nodiscard]] constexpr Vec3 rotateInverse(Quat q, Vec3 v) noexcept {
  return rotate(conjugate(q), v);
}

/// Rotation of `angle_rad` about `axis`. The axis is normalized internally; a
/// zero axis gives the identity rotation.
[[nodiscard]] inline Quat fromAxisAngle(Vec3 axis, double angle_rad) noexcept {
  const Vec3 a = normalized(axis);
  if (norm(a) == 0.0) {
    return Quat::identity();
  }
  const double s = std::sin(0.5 * angle_rad);
  return {std::cos(0.5 * angle_rad), a.x * s, a.y * s, a.z * s};
}

/// Smallest rotation angle (rad, in [0, pi]) that takes attitude a to attitude b.
/// Both must be unit quaternions. q and -q are the same attitude.
[[nodiscard]] inline double angleBetween(Quat a, Quat b) noexcept {
  const Quat e = conjugate(a) * b;
  const double vec_norm = std::sqrt(e.x * e.x + e.y * e.y + e.z * e.z);
  return 2.0 * std::atan2(vec_norm, std::fabs(e.w));
}

// ------------------------------------------------- Euler <-> quaternion
[[nodiscard]] inline Quat fromEuler(EulerAngles e) noexcept {
  const double cr = std::cos(e.roll * 0.5);
  const double sr = std::sin(e.roll * 0.5);
  const double cp = std::cos(e.pitch * 0.5);
  const double sp = std::sin(e.pitch * 0.5);
  const double cy = std::cos(e.yaw * 0.5);
  const double sy = std::sin(e.yaw * 0.5);

  return {cr * cp * cy + sr * sp * sy,
          sr * cp * cy - cr * sp * sy,
          cr * sp * cy + sr * cp * sy,
          cr * cp * sy - sr * sp * cy};
}

/// Convert to ZYX Euler angles.
/// Gimbal lock: at pitch = +/-90 deg, roll and yaw are not individually defined
/// (only roll - yaw at +90, or roll + yaw at -90, matters). There this returns
/// roll = 0 and puts the whole combined rotation into yaw, so the result is
/// finite and fromEuler(toEuler(q)) still reproduces the same attitude.
[[nodiscard]] inline EulerAngles toEuler(Quat q) noexcept {
  constexpr double kGimbalLimit = 1.0 - 1e-12;  // |sin(pitch)| beyond this is treated as lock

  // Rounding can push the argument slightly past +/-1; clamp so asin never returns NaN.
  const double sinp = clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);

  if (sinp >= kGimbalLimit) {  // pitch = +90 deg: only (roll - yaw) is observable
    return {0.0, 0.5 * kPi, -2.0 * std::atan2(q.x, q.w)};
  }
  if (sinp <= -kGimbalLimit) {  // pitch = -90 deg: only (roll + yaw) is observable
    return {0.0, -0.5 * kPi, 2.0 * std::atan2(q.x, q.w)};
  }

  const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
  const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
  const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
  const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);

  return {std::atan2(sinr_cosp, cosr_cosp), std::asin(sinp), std::atan2(siny_cosp, cosy_cosp)};
}

// ------------------------------------------------------------- integration
/// Advance attitude q by a constant BODY-frame angular rate over dt seconds.
/// Exact for constant rate; result is renormalized.
/// @param omega_rad_s body-frame angular rate (rad/s)
/// @param dt          time step (s)
[[nodiscard]] inline Quat integrate(Quat q, Vec3 omega_rad_s, double dt) noexcept {
  constexpr double kSmallRate = 1e-9;  // rad/s, below this use the first-order form
  const double omega_norm = norm(omega_rad_s);
  const double half_angle = 0.5 * omega_norm * dt;

  Quat dq = Quat::identity();
  if (omega_norm > kSmallRate) {
    const double scale = std::sin(half_angle) / omega_norm;
    dq = {std::cos(half_angle), omega_rad_s.x * scale, omega_rad_s.y * scale,
          omega_rad_s.z * scale};
  } else {
    dq = {1.0, 0.5 * omega_rad_s.x * dt, 0.5 * omega_rad_s.y * dt, 0.5 * omega_rad_s.z * dt};
  }

  // Renormalize to prevent drift over long runs.
  return normalized(q * dq);
}

}  // namespace quad
#endif  // QUAD_CORE_MATH_HPP