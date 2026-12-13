#include <gtest/gtest.h>
#include "core/math.hpp"
#include <cmath>
#include <limits>

using namespace quad;

constexpr double kTol = 1e-9;

// Helper to check Vec3 equality within tolerance
void ExpectVec3Near(quad::Vec3 actual, quad::Vec3 expected, double tol = kTol) {
  EXPECT_NEAR(actual.x, expected.x, tol);
  EXPECT_NEAR(actual.y, expected.y, tol);
  EXPECT_NEAR(actual.z, expected.z, tol);
}

// Helper to check Quat equality (accounting for double-cover: q == -q)
void ExpectQuatEquivalent(quad::Quat actual, quad::Quat expected, double tol = kTol) {
  const double dot_val = actual.w * expected.w + actual.x * expected.x +
                         actual.y * expected.y + actual.z * expected.z;
  const double sign = (dot_val < 0.0) ? -1.0 : 1.0;

  EXPECT_NEAR(actual.w * sign, expected.w, tol);
  EXPECT_NEAR(actual.x * sign, expected.x, tol);
  EXPECT_NEAR(actual.y * sign, expected.y, tol);
  EXPECT_NEAR(actual.z * sign, expected.z, tol);
}

// ============================================================================
// 1. Scalar Helpers (clamp, degToRad, radToDeg)
// ============================================================================

TEST(MathHelpersTest, ClampBoundsAndInterior) {
  EXPECT_DOUBLE_EQ(quad::clamp(0.5, -1.0, 1.0), 0.5);
  EXPECT_DOUBLE_EQ(quad::clamp(-1.5, -1.0, 1.0), -1.0);
  EXPECT_DOUBLE_EQ(quad::clamp(1.5, -1.0, 1.0), 1.0);
  EXPECT_DOUBLE_EQ(quad::clamp(-1.0, -1.0, 1.0), -1.0);
  EXPECT_DOUBLE_EQ(quad::clamp(1.0, -1.0, 1.0), 1.0);
}

TEST(MathHelpersTest, AngleConversions) {
  EXPECT_NEAR(quad::degToRad(0.0), 0.0, kTol);
  EXPECT_NEAR(quad::degToRad(90.0), quad::kPi / 2.0, kTol);
  EXPECT_NEAR(quad::degToRad(180.0), quad::kPi, kTol);
  EXPECT_NEAR(quad::degToRad(-45.0), -quad::kPi / 4.0, kTol);

  EXPECT_NEAR(quad::radToDeg(quad::kPi), 180.0, kTol);
  EXPECT_NEAR(quad::radToDeg(quad::degToRad(37.5)), 37.5, kTol);
}

// ============================================================================
// 2. Vec3 Operations
// ============================================================================

TEST(Vec3Test, DefaultAndZeroConstruction) {
  constexpr quad::Vec3 def{};
  EXPECT_DOUBLE_EQ(def.x, 0.0);
  EXPECT_DOUBLE_EQ(def.y, 0.0);
  EXPECT_DOUBLE_EQ(def.z, 0.0);

  constexpr quad::Vec3 z = quad::Vec3::zero();
  ExpectVec3Near(z, {0.0, 0.0, 0.0});
}

TEST(Vec3Test, ArithmeticAndScaling) {
  constexpr quad::Vec3 a{1.0, -2.0, 3.0};
  constexpr quad::Vec3 b{4.0, 5.0, -6.0};

  ExpectVec3Near(a + b, {5.0, 3.0, -3.0});
  ExpectVec3Near(a - b, {-3.0, -7.0, 9.0});
  ExpectVec3Near(2.5 * a, {2.5, -5.0, 7.5});
  ExpectVec3Near(a * 2.5, {2.5, -5.0, 7.5});
  ExpectVec3Near(0.0 * a, quad::Vec3::zero());
}

TEST(Vec3Test, DotAndCrossProducts) {
  constexpr quad::Vec3 x{1.0, 0.0, 0.0};
  constexpr quad::Vec3 y{0.0, 1.0, 0.0};
  constexpr quad::Vec3 z{0.0, 0.0, 1.0};

  // Orthogonality & right-hand rule (FRD / NED)
  EXPECT_DOUBLE_EQ(quad::dot(x, y), 0.0);
  EXPECT_DOUBLE_EQ(quad::dot({1.0, 2.0, 3.0}, {4.0, -5.0, 6.0}), 12.0);

  ExpectVec3Near(quad::cross(x, y), z);
  ExpectVec3Near(quad::cross(y, z), x);
  ExpectVec3Near(quad::cross(z, x), y);
  ExpectVec3Near(quad::cross(y, x), {-0.0, -0.0, -1.0});
}

TEST(Vec3Test, NormAndNormalized) {
  const quad::Vec3 v{3.0, 4.0, 12.0};
  EXPECT_NEAR(quad::norm(v), 13.0, kTol);

  const quad::Vec3 u = quad::normalized(v);
  EXPECT_NEAR(quad::norm(u), 1.0, kTol);
  ExpectVec3Near(u, {3.0 / 13.0, 4.0 / 13.0, 12.0 / 13.0});

  // Zero and sub-epsilon vectors must safely return zero (no NaN)
  const quad::Vec3 zero_norm = quad::normalized(quad::Vec3::zero());
  EXPECT_FALSE(std::isnan(zero_norm.x));
  ExpectVec3Near(zero_norm, quad::Vec3::zero());

  const double tiny = 0.5 * std::numeric_limits<double>::epsilon();
  ExpectVec3Near(quad::normalized(quad::Vec3{tiny, 0.0, 0.0}), quad::Vec3::zero());
}

// ============================================================================
// 3. Quaternion Operations & NED/FRD Rotations
// ============================================================================

TEST(QuatTest, IdentityConjugateAndNorm) {
  constexpr quad::Quat id = quad::Quat::identity();
  EXPECT_NEAR(quad::norm(id), 1.0, kTol);

  const quad::Quat q{1.0, 2.0, 3.0, 4.0};
  const quad::Quat qc = quad::conjugate(q);
  EXPECT_DOUBLE_EQ(qc.w, 1.0);
  EXPECT_DOUBLE_EQ(qc.x, -2.0);
  EXPECT_DOUBLE_EQ(qc.y, -3.0);
  EXPECT_DOUBLE_EQ(qc.z, -4.0);

  const quad::Quat qn = quad::normalized(q);
  EXPECT_NEAR(quad::norm(qn), 1.0, kTol);

  // Zero quaternion normalizes safely to identity
  const quad::Quat q_zero_norm = quad::normalized({0.0, 0.0, 0.0, 0.0});
  ExpectQuatEquivalent(q_zero_norm, id);
}

TEST(QuatTest, ProductComposition) {
  // +90 deg yaw followed by +90 deg yaw = +180 deg yaw
  const quad::Quat yaw90 = quad::fromEuler({0.0, 0.0, quad::degToRad(90.0)});
  const quad::Quat yaw180 = quad::fromEuler({0.0, 0.0, quad::degToRad(180.0)});

  ExpectQuatEquivalent(yaw90 * yaw90, yaw180);
  ExpectQuatEquivalent(yaw90 * quad::conjugate(yaw90), quad::Quat::identity());
}

TEST(QuatTest, NedFrdRotationsAndInverse) {
  // 1. +90 deg Yaw (nose turns right from North toward East)
  // Body Forward [1, 0, 0] -> World East [0, 1, 0]
  const quad::Quat q_yaw90 = quad::fromEuler({0.0, 0.0, quad::degToRad(90.0)});
  const quad::Vec3 v_body_fwd{1.0, 0.0, 0.0};
  const quad::Vec3 v_ned = quad::rotate(q_yaw90, v_body_fwd);
  ExpectVec3Near(v_ned, {0.0, 1.0, 0.0});

  // Inverse transforms World East [0, 1, 0] back to Body Forward [1, 0, 0]
  ExpectVec3Near(quad::rotateInverse(q_yaw90, v_ned), v_body_fwd);

  // 2. +90 deg Pitch (nose pitches UP toward -Down / Zenith)
  // Body Forward [1, 0, 0] -> World Up [0, 0, -1]
  const quad::Quat q_pitch90 = quad::fromEuler({0.0, quad::degToRad(90.0), 0.0});
  ExpectVec3Near(quad::rotate(q_pitch90, v_body_fwd), {0.0, 0.0, -1.0});

  // 3. +90 deg Roll (right wing drops Down)
  // Body Right [0, 1, 0] -> World Down [0, 0, 1]
  const quad::Quat q_roll90 = quad::fromEuler({quad::degToRad(90.0), 0.0, 0.0});
  const quad::Vec3 v_body_right{0.0, 1.0, 0.0};
  ExpectVec3Near(quad::rotate(q_roll90, v_body_right), {0.0, 0.0, 1.0});
}

// ============================================================================
// 4. Euler Conversions & Attitude Integration
// ============================================================================

TEST(QuatTest, EulerRoundTripAndGimbalLock) {
  const quad::EulerAngles orig{
      quad::degToRad(25.0),
      quad::degToRad(-15.0),
      quad::degToRad(110.0)};

  const quad::Quat q = quad::fromEuler(orig);
  const quad::EulerAngles recovered = quad::toEuler(q);

  EXPECT_NEAR(recovered.roll, orig.roll, kTol);
  EXPECT_NEAR(recovered.pitch, orig.pitch, kTol);
  EXPECT_NEAR(recovered.yaw, orig.yaw, kTol);

  // Gimbal lock (+90 deg pitch) with slight floating-point overshoot must not produce NaN
  quad::Quat q_gimbal = quad::fromEuler({0.0, quad::degToRad(90.0), 0.0});
  q_gimbal.w *= 1.0000000000000002;  // Force sinp slightly > 1.0 before clamp
  const quad::EulerAngles gimbal_euler = quad::toEuler(q_gimbal);

  EXPECT_FALSE(std::isnan(gimbal_euler.roll));
  EXPECT_FALSE(std::isnan(gimbal_euler.pitch));
  EXPECT_FALSE(std::isnan(gimbal_euler.yaw));
  EXPECT_NEAR(gimbal_euler.pitch, quad::degToRad(90.0), kTol);
}

TEST(QuatTest, IntegrateConstantAngularRate) {
  // Rotate around body Z (yaw) at 90 deg/s for 1.0 second in 1000 steps (dt = 1 ms)
  quad::Quat q = quad::Quat::identity();
  const quad::Vec3 omega{0.0, 0.0, quad::degToRad(90.0)};
  const double dt = 0.001;

  for (int i = 0; i < 1000; ++i) {
    q = quad::integrate(q, omega, dt);
  }

  const quad::Quat expected = quad::fromEuler({0.0, 0.0, quad::degToRad(90.0)});
  EXPECT_NEAR(quad::norm(q), 1.0, kTol);
  ExpectQuatEquivalent(q, expected, 1e-7);

  // Zero angular rate must preserve attitude without NaN
  const quad::Quat q_still = quad::integrate(q, quad::Vec3::zero(), dt);
  ExpectQuatEquivalent(q_still, q);
} // namespace