/// @file core/math.hpp
/// @brief Basic Compututational Script
///
/// Conventions: see docs/conventions.md
///   Frames: world = NED, body = FRD
///   Units:  SI (m, s, kg, N, rad)
/// Dependencies: list any other core headers this one needs.
/// Constraints: no heap allocation, no exceptions, no I/O, no clock access.

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

#include "core/math.hpp"  // project headers come after standard headers

namespace quad {

// ---------------------------------------------------------------- constants
inline constexpr double kPi = 3.14159265358979323846; // Pi
inline constexpr double kGravity = 9.81;   ///< m/s^2

// -------------------------------------------------------------------- types
/// 3-component vector
struct Vec3 {
  double x{0.0};
  double y{0.0};
  double z{0.0};

  static constexpr Vec3 zero() { return {0.0, 0.0, 0.0}; }
};

/// Euler angles in std convention
struct EulerAngles {
    double roll{0.0};   // phi:   rotation about X
    double pitch{0.0};  // theta: rotation about Y
    double yaw{0.0};    // psi:   rotation about Z
};

/// Quaternion Definition
struct Quat {
    double w{1.0};
    double x{0.0};
    double y{0.0};
    double z{0.0};

    [[nodiscard]] static constexpr Quat identity() noexcept {
        return {1.0, 0.0, 0.0, 0.0};
    }
};

// ---------------------------------------------------------- free functions
// Helper functions
[[nodiscard]] constexpr double clamp(double val, double lo, double hi) noexcept {
    return (val < lo) ? lo : (val > hi) ? hi : val;
}
[[nodiscard]] constexpr double degToRad(double deg) noexcept {
    return deg * (kPi / 180.0);
}
[[nodiscard]] constexpr double radToDeg(double rad) noexcept {
    return rad * (180.0 / kPi);
}

// Vector Arithmetic
[[nodiscard]] constexpr Vec3 operator+(Vec3 a, Vec3 b) noexcept { return Vec3{ a.x + b.x, a.y + b.y, a.z + b.z }; };
[[nodiscard]] constexpr Vec3 operator-(Vec3 a, Vec3 b) noexcept { return Vec3{ a.x - b.x, a.y - b.y, a.z - b.z }; };
[[nodiscard]] constexpr Vec3 operator*(double s, Vec3 v) noexcept { return Vec3{ v.x * s, v.y * s, v.z * s }; };
[[nodiscard]] constexpr Vec3 operator*(Vec3 v, double s) noexcept { return s * v; }; 

// Vector Products and measures
[[nodiscard]] constexpr double dot(Vec3 a, Vec3 b) noexcept { return a.x * b.x + a.y * b.y + a.z * b.z; };
[[nodiscard]] constexpr Vec3 cross(Vec3 a, Vec3 b) noexcept { return Vec3{ a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x }; };
[[nodiscard]] inline double norm(Vec3 v) noexcept { return std::sqrt(dot(v,v)); };       
[[nodiscard]] inline Vec3 normalized(Vec3 v) noexcept{
    const double n = norm(v);
    if (n <= std::numeric_limits<double>::epsilon()) {
        return Vec3::zero();
    }
    return v * (1.0 / n);
}

// Quaternion Operations
[[nodiscard]] constexpr Quat operator*(Quat a, Quat b) noexcept {
    return {
        a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
        a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
        a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
        a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w
    };
}
[[nodiscard]] constexpr Quat conjugate(Quat q) noexcept {
    return {q.w, -q.x, -q.y, -q.z};
}
[[nodiscard]] inline double norm(Quat q) noexcept {
    return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
}
[[nodiscard]] inline Quat normalized(Quat q) noexcept {
    const double n = norm(q);
    if (n <= std::numeric_limits<double>::epsilon()) {
        return Quat::identity(); // Safe fallback: zero-rotation quaternion
    }
    const double inv_n = 1.0 / n;
    return {q.w * inv_n, q.x * inv_n, q.y * inv_n, q.z * inv_n};
}

// Vector Rotations
[[nodiscard]] constexpr Vec3 rotate(Quat q, Vec3 v) noexcept {
    const Vec3 u{q.x, q.y, q.z};
    const Vec3 t = 2.0 * cross(u, v);
    return v + (q.w * t) + cross(u, t);
}
[[nodiscard]] constexpr Vec3 rotateInverse(Quat q, Vec3 v) noexcept {
    return rotate(conjugate(q), v);
}

// Euler Angles <-> Quaternion
[[nodiscard]] inline Quat fromEuler(EulerAngles e) noexcept {
    const double cr = std::cos(e.roll * 0.5);
    const double sr = std::sin(e.roll * 0.5);
    const double cp = std::cos(e.pitch * 0.5);
    const double sp = std::sin(e.pitch * 0.5);
    const double cy = std::cos(e.yaw * 0.5);
    const double sy = std::sin(e.yaw * 0.5);

    return {
        cr * cp * cy + sr * sp * sy,
        sr * cp * cy - cr * sp * sy,
        cr * sp * cy + sr * cp * sy,
        cr * cp * sy - sr * sp * cy
    };
}

[[nodiscard]] inline EulerAngles toEuler(Quat q) noexcept {
    // Roll (x-axis rotation)
    const double sinr_cosp = 2.0 * (q.w * q.x + q.y * q.z);
    const double cosr_cosp = 1.0 - 2.0 * (q.x * q.x + q.y * q.y);
    const double roll = std::atan2(sinr_cosp, cosr_cosp);

    // Pitch (y-axis rotation) — clamped to avoid NaN from std::asin near +-90 deg
    const double sinp = clamp(2.0 * (q.w * q.y - q.z * q.x), -1.0, 1.0);
    const double pitch = std::asin(sinp);

    // Yaw (z-axis rotation)
    const double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    const double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    const double yaw = std::atan2(siny_cosp, cosy_cosp);

    return {roll, pitch, yaw};
}

[[nodiscard]] inline Quat integrate(Quat q, Vec3 omega_rad_s, double dt) noexcept {
    const double omega_norm = norm(omega_rad_s);
    const double half_angle = 0.5 * omega_norm * dt;

    Quat dq = Quat::identity();
    if (omega_norm > std::numeric_limits<double>::epsilon()) {
        // sin(theta/2) / |omega| avoids dividing omega by zero
        const double scale = std::sin(half_angle) / omega_norm;
        dq = {
            std::cos(half_angle),
            omega_rad_s.x * scale,
            omega_rad_s.y * scale,
            omega_rad_s.z * scale
        };
    } else {
        // First-order Taylor approximation for very small rates: dq ≈ [1, 0.5 * omega * dt]
        dq = {
            1.0,
            0.5 * omega_rad_s.x * dt,
            0.5 * omega_rad_s.y * dt,
            0.5 * omega_rad_s.z * dt
        };
    }

    // Re-normalize to prevent numerical drift over long simulations
    return normalized(q * dq);
}

// ------------------------------------------------------------------ classes
/// A module with internal state (estimator, controller, filter).
class ExampleModule {
 public:
  struct Config {
    double gain{1.0};  ///< units
  };

  explicit ExampleModule(const Config& cfg) noexcept : cfg_(cfg) {}

  void reset() noexcept { state_ = State{}; }

  /// Advance one step. dt is passed in; never read a clock inside core/.
  [[nodiscard]] double update(double input, double dt) noexcept;

 private:
  struct State {
    double integrator{0.0};
  };

  Config cfg_;
  State state_;
};

}  // namespace quad