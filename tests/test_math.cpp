#include <gtest/gtest.h>
#include "core/math.hpp"
#include <cmath>
#include <limits>

namespace {

using quad::EulerAngles;
using quad::Quat;
using quad::Vec3;

constexpr double kTol = 1e-9;

// --- Compile-time checks: these functions must stay usable in constant expressions ---
static_assert(quad::dot(Vec3{1.0, 0.0, 0.0}, Vec3{0.0, 1.0, 0.0}) == 0.0, "dot must be constexpr");
static_assert((Vec3{1.0, 2.0, 3.0} + Vec3{1.0, 1.0, 1.0}).x == 2.0, "operator+ must be constexpr");
static_assert(quad::rotate(Quat::identity(), Vec3{1.0, 2.0, 3.0}).y == 2.0, "rotate must be constexpr");
static_assert(quad::clamp(5.0, 0.0, 1.0) == 1.0, "clamp must be constexpr");

// --- Assertion helpers: report both vectors and the line of the calling test ---
::testing::AssertionResult Vec3Near(Vec3 actual, Vec3 expected, double tol = kTol) {
  if (std::fabs(actual.x - expected.x) > tol || std::fabs(actual.y - expected.y) > tol ||
      std::fabs(actual.z - expected.z) > tol) {
    return ::testing::AssertionFailure()
           << "got (" << actual.x << ", " << actual.y << ", " << actual.z << ") expected ("
           << expected.x << ", " << expected.y << ", " << expected.z << ") tol " << tol;
  }
  return ::testing::AssertionSuccess();
}

// q and -q are the same attitude, so compare up to sign.
::testing::AssertionResult QuatEquivalent(Quat actual, Quat expected, double tol = kTol) {
  const double d = actual.w * expected.w + actual.x * expected.x + actual.y * expected.y +
                   actual.z * expected.z;
  const double s = (d < 0.0) ? -1.0 : 1.0;
  if (std::fabs(actual.w * s - expected.w) > tol || std::fabs(actual.x * s - expected.x) > tol ||
      std::fabs(actual.y * s - expected.y) > tol || std::fabs(actual.z * s - expected.z) > tol) {
    return ::testing::AssertionFailure()
           << "got (" << actual.w << ", " << actual.x << ", " << actual.y << ", " << actual.z
           << ") expected (" << expected.w << ", " << expected.x << ", " << expected.y << ", "
           << expected.z << ") tol " << tol;
  }
  return ::testing::AssertionSuccess();
}

Quat yaw(double deg) { return quad::fromEuler({0.0, 0.0, quad::degToRad(deg)}); }
Quat pitch(double deg) { return quad::fromEuler({0.0, quad::degToRad(deg), 0.0}); }
Quat roll(double deg) { return quad::fromEuler({quad::degToRad(deg), 0.0, 0.0}); }

// ============================================================================
// Scalar helpers
// ============================================================================

TEST(MathHelpers, ClampBoundsAndInterior) {
  EXPECT_DOUBLE_EQ(quad::clamp(0.5, -1.0, 1.0), 0.5);
  EXPECT_DOUBLE_EQ(quad::clamp(-1.5, -1.0, 1.0), -1.0);
  EXPECT_DOUBLE_EQ(quad::clamp(1.5, -1.0, 1.0), 1.0);
  EXPECT_DOUBLE_EQ(quad::clamp(-1.0, -1.0, 1.0), -1.0);
  EXPECT_DOUBLE_EQ(quad::clamp(1.0, -1.0, 1.0), 1.0);
}

TEST(MathHelpers, AngleConversions) {
  EXPECT_NEAR(quad::degToRad(0.0), 0.0, kTol);
  EXPECT_NEAR(quad::degToRad(90.0), quad::kPi / 2.0, kTol);
  EXPECT_NEAR(quad::degToRad(180.0), quad::kPi, kTol);
  EXPECT_NEAR(quad::degToRad(-45.0), -quad::kPi / 4.0, kTol);
  EXPECT_NEAR(quad::radToDeg(quad::kPi), 180.0, kTol);
  EXPECT_NEAR(quad::radToDeg(quad::degToRad(37.5)), 37.5, kTol);
}

TEST(MathHelpers, WrapPi) {
  EXPECT_NEAR(quad::wrapPi(0.0), 0.0, kTol);
  EXPECT_NEAR(quad::wrapPi(0.5), 0.5, kTol);
  EXPECT_NEAR(quad::wrapPi(quad::kTwoPi), 0.0, kTol);
  EXPECT_NEAR(quad::wrapPi(1.5 * quad::kPi), -0.5 * quad::kPi, kTol);
  EXPECT_NEAR(quad::wrapPi(-1.5 * quad::kPi), 0.5 * quad::kPi, kTol);
  EXPECT_NEAR(quad::wrapPi(3.5 * quad::kPi), -0.5 * quad::kPi, kTol);
  // A yaw error across the +/-180 deg seam is a small step, not ~360 deg.
  EXPECT_NEAR(quad::wrapPi(quad::degToRad(-179.0) - quad::degToRad(179.0)), quad::degToRad(2.0), kTol);
  // Result is always within [-pi, pi]
  for (double a = -20.0; a <= 20.0; a += 0.37) {
    const double w = quad::wrapPi(a);
    EXPECT_LE(w, quad::kPi + kTol);
    EXPECT_GE(w, -quad::kPi - kTol);
  }
}

TEST(MathHelpers, IsFinite) {
  const double inf = std::numeric_limits<double>::infinity();
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_TRUE(quad::isFinite(1.0));
  EXPECT_FALSE(quad::isFinite(nan));
  EXPECT_FALSE(quad::isFinite(inf));
  EXPECT_TRUE(quad::isFinite(Vec3{1.0, 2.0, 3.0}));
  EXPECT_FALSE(quad::isFinite(Vec3{1.0, nan, 3.0}));
  EXPECT_TRUE(quad::isFinite(Quat::identity()));
  EXPECT_FALSE(quad::isFinite(Quat{1.0, 0.0, inf, 0.0}));
}

// ============================================================================
// Vec3
// ============================================================================

TEST(Vec3Test, DefaultAndZeroConstruction) {
  constexpr Vec3 def{};
  EXPECT_DOUBLE_EQ(def.x, 0.0);
  EXPECT_DOUBLE_EQ(def.y, 0.0);
  EXPECT_DOUBLE_EQ(def.z, 0.0);
  EXPECT_TRUE(Vec3Near(Vec3::zero(), {0.0, 0.0, 0.0}));
}

TEST(Vec3Test, ArithmeticAndScaling) {
  constexpr Vec3 a{1.0, -2.0, 3.0};
  constexpr Vec3 b{4.0, 5.0, -6.0};

  EXPECT_TRUE(Vec3Near(a + b, {5.0, 3.0, -3.0}));
  EXPECT_TRUE(Vec3Near(a - b, {-3.0, -7.0, 9.0}));
  EXPECT_TRUE(Vec3Near(-a, {-1.0, 2.0, -3.0}));
  EXPECT_TRUE(Vec3Near(2.5 * a, {2.5, -5.0, 7.5}));
  EXPECT_TRUE(Vec3Near(a * 2.5, {2.5, -5.0, 7.5}));
  EXPECT_TRUE(Vec3Near(a / 2.0, {0.5, -1.0, 1.5}));
  EXPECT_TRUE(Vec3Near(0.0 * a, Vec3::zero()));
}

TEST(Vec3Test, CompoundAssignment) {
  Vec3 v{1.0, 2.0, 3.0};
  v += Vec3{1.0, 1.0, 1.0};
  EXPECT_TRUE(Vec3Near(v, {2.0, 3.0, 4.0}));
  v -= Vec3{2.0, 2.0, 2.0};
  EXPECT_TRUE(Vec3Near(v, {0.0, 1.0, 2.0}));
  v *= 3.0;
  EXPECT_TRUE(Vec3Near(v, {0.0, 3.0, 6.0}));
  v /= 3.0;
  EXPECT_TRUE(Vec3Near(v, {0.0, 1.0, 2.0}));
}

TEST(Vec3Test, DotAndCrossProducts) {
  constexpr Vec3 x{1.0, 0.0, 0.0};
  constexpr Vec3 y{0.0, 1.0, 0.0};
  constexpr Vec3 z{0.0, 0.0, 1.0};

  EXPECT_DOUBLE_EQ(quad::dot(x, y), 0.0);
  EXPECT_DOUBLE_EQ(quad::dot(Vec3{1.0, 2.0, 3.0}, Vec3{4.0, -5.0, 6.0}), 12.0);

  // Right-hand rule
  EXPECT_TRUE(Vec3Near(quad::cross(x, y), z));
  EXPECT_TRUE(Vec3Near(quad::cross(y, z), x));
  EXPECT_TRUE(Vec3Near(quad::cross(z, x), y));
  // Anti-commutative, and a x a = 0
  EXPECT_TRUE(Vec3Near(quad::cross(y, x), {0.0, 0.0, -1.0}));
  const Vec3 a{1.0, -2.0, 3.0};
  const Vec3 b{-4.0, 5.0, 6.0};
  EXPECT_TRUE(Vec3Near(quad::cross(a, b), -quad::cross(b, a)));
  EXPECT_TRUE(Vec3Near(quad::cross(a, a), Vec3::zero()));
  // Result is perpendicular to both inputs
  EXPECT_NEAR(quad::dot(quad::cross(a, b), a), 0.0, kTol);
  EXPECT_NEAR(quad::dot(quad::cross(a, b), b), 0.0, kTol);
}

TEST(Vec3Test, NormAndNormalized) {
  const Vec3 v{3.0, 4.0, 12.0};
  EXPECT_NEAR(quad::norm(v), 13.0, kTol);

  const Vec3 u = quad::normalized(v);
  EXPECT_NEAR(quad::norm(u), 1.0, kTol);
  EXPECT_TRUE(Vec3Near(u, {3.0 / 13.0, 4.0 / 13.0, 12.0 / 13.0}));

  // Zero and sub-epsilon vectors return zero (never NaN)
  EXPECT_TRUE(quad::isFinite(quad::normalized(Vec3::zero())));
  EXPECT_TRUE(Vec3Near(quad::normalized(Vec3::zero()), Vec3::zero()));
  const double tiny = 0.5 * std::numeric_limits<double>::epsilon();
  EXPECT_TRUE(Vec3Near(quad::normalized(Vec3{tiny, 0.0, 0.0}), Vec3::zero()));

  // Large magnitudes still normalize
  EXPECT_NEAR(quad::norm(quad::normalized(Vec3{1e8, -2e8, 3e8})), 1.0, kTol);
}

// ============================================================================
// Quaternion algebra
// ============================================================================

TEST(QuatTest, IdentityConjugateAndNorm) {
  constexpr Quat id = Quat::identity();
  EXPECT_NEAR(quad::norm(id), 1.0, kTol);

  const Quat q{1.0, 2.0, 3.0, 4.0};
  const Quat qc = quad::conjugate(q);
  EXPECT_DOUBLE_EQ(qc.w, 1.0);
  EXPECT_DOUBLE_EQ(qc.x, -2.0);
  EXPECT_DOUBLE_EQ(qc.y, -3.0);
  EXPECT_DOUBLE_EQ(qc.z, -4.0);

  EXPECT_NEAR(quad::norm(quad::normalized(q)), 1.0, kTol);

  // A zero quaternion normalizes safely to identity
  EXPECT_TRUE(QuatEquivalent(quad::normalized(Quat{0.0, 0.0, 0.0, 0.0}), id));
}

TEST(QuatTest, ProductComposition) {
  EXPECT_TRUE(QuatEquivalent(yaw(90.0) * yaw(90.0), yaw(180.0)));
  EXPECT_TRUE(QuatEquivalent(yaw(90.0) * quad::conjugate(yaw(90.0)), Quat::identity()));
}

TEST(QuatTest, ProductIsNotCommutative) {
  const Quat a = yaw(90.0) * pitch(90.0);
  const Quat b = pitch(90.0) * yaw(90.0);
  EXPECT_GT(quad::angleBetween(a, b), 0.1);
}

TEST(QuatTest, ProductOrderMatchesSequentialRotation) {
  // (a * b) applies b first, then a.
  const Quat a = quad::fromEuler({0.3, 0.2, 0.5});
  const Quat b = quad::fromEuler({-0.4, 0.1, 1.1});
  const Vec3 v{1.0, 2.0, 3.0};
  EXPECT_TRUE(Vec3Near(quad::rotate(a * b, v), quad::rotate(a, quad::rotate(b, v))));
}

TEST(QuatTest, RotationPreservesLengthAndSignDoesNotMatter) {
  const Quat q = quad::fromEuler({0.7, -0.3, 2.1});
  const Vec3 v{1.0, -2.0, 3.0};
  EXPECT_NEAR(quad::norm(quad::rotate(q, v)), quad::norm(v), kTol);

  const Quat neg{-q.w, -q.x, -q.y, -q.z};
  EXPECT_TRUE(Vec3Near(quad::rotate(q, v), quad::rotate(neg, v)));
}

TEST(QuatTest, NedFrdRotationsAndInverse) {
  // +90 deg yaw: body forward -> world East
  const Vec3 fwd{1.0, 0.0, 0.0};
  const Vec3 v_ned = quad::rotate(yaw(90.0), fwd);
  EXPECT_TRUE(Vec3Near(v_ned, {0.0, 1.0, 0.0}));
  EXPECT_TRUE(Vec3Near(quad::rotateInverse(yaw(90.0), v_ned), fwd));

  // +90 deg pitch: nose up, body forward -> world Up (-z in NED)
  EXPECT_TRUE(Vec3Near(quad::rotate(pitch(90.0), fwd), {0.0, 0.0, -1.0}));

  // +90 deg roll: right wing down, body right -> world Down (+z in NED)
  EXPECT_TRUE(Vec3Near(quad::rotate(roll(90.0), Vec3{0.0, 1.0, 0.0}), {0.0, 0.0, 1.0}));
}

TEST(QuatTest, FromAxisAngle) {
  EXPECT_TRUE(QuatEquivalent(quad::fromAxisAngle({0.0, 0.0, 1.0}, quad::degToRad(90.0)), yaw(90.0)));
  EXPECT_TRUE(QuatEquivalent(quad::fromAxisAngle({0.0, 1.0, 0.0}, quad::degToRad(90.0)), pitch(90.0)));
  // Axis is normalized internally
  EXPECT_TRUE(QuatEquivalent(quad::fromAxisAngle({0.0, 0.0, 5.0}, quad::degToRad(90.0)), yaw(90.0)));
  // Zero axis gives identity
  EXPECT_TRUE(QuatEquivalent(quad::fromAxisAngle(Vec3::zero(), 1.0), Quat::identity()));
}

TEST(QuatTest, AngleBetween) {
  EXPECT_NEAR(quad::angleBetween(Quat::identity(), Quat::identity()), 0.0, kTol);
  EXPECT_NEAR(quad::angleBetween(Quat::identity(), yaw(90.0)), quad::kPi / 2.0, kTol);
  EXPECT_NEAR(quad::angleBetween(yaw(10.0), yaw(40.0)), quad::degToRad(30.0), kTol);
  // Symmetric, and q vs -q is zero angle
  EXPECT_NEAR(quad::angleBetween(yaw(40.0), yaw(10.0)), quad::degToRad(30.0), kTol);
  const Quat q = yaw(25.0);
  EXPECT_NEAR(quad::angleBetween(q, Quat{-q.w, -q.x, -q.y, -q.z}), 0.0, kTol);
  // Never exceeds pi
  EXPECT_LE(quad::angleBetween(Quat::identity(), yaw(180.0)), quad::kPi + kTol);
}

// ============================================================================
// Euler conversions
// ============================================================================

TEST(EulerTest, RoundTripSinglePoint) {
  const EulerAngles orig{quad::degToRad(25.0), quad::degToRad(-15.0), quad::degToRad(110.0)};
  const EulerAngles back = quad::toEuler(quad::fromEuler(orig));
  EXPECT_NEAR(back.roll, orig.roll, kTol);
  EXPECT_NEAR(back.pitch, orig.pitch, kTol);
  EXPECT_NEAR(back.yaw, orig.yaw, kTol);
}

TEST(EulerTest, RoundTripSweepAwayFromGimbalLock) {
  for (double r = -170.0; r <= 170.0; r += 20.0) {
    for (double p = -80.0; p <= 80.0; p += 20.0) {
      for (double y = -170.0; y <= 170.0; y += 30.0) {
        const EulerAngles orig{quad::degToRad(r), quad::degToRad(p), quad::degToRad(y)};
        const EulerAngles back = quad::toEuler(quad::fromEuler(orig));
        ASSERT_NEAR(back.roll, orig.roll, kTol) << "r=" << r << " p=" << p << " y=" << y;
        ASSERT_NEAR(back.pitch, orig.pitch, kTol) << "r=" << r << " p=" << p << " y=" << y;
        ASSERT_NEAR(back.yaw, orig.yaw, kTol) << "r=" << r << " p=" << p << " y=" << y;
      }
    }
  }
}

TEST(EulerTest, YawWrapsAcrossPlusMinus180) {
  EXPECT_NEAR(quad::toEuler(yaw(179.9)).yaw, quad::degToRad(179.9), kTol);
  EXPECT_NEAR(quad::toEuler(yaw(180.1)).yaw, quad::degToRad(-179.9), kTol);
}

TEST(EulerTest, GimbalLockIsFiniteAndPreservesAttitude) {
  for (const double sign : {1.0, -1.0}) {
    Quat q = quad::fromEuler({quad::degToRad(20.0), sign * quad::degToRad(90.0), quad::degToRad(35.0)});
    // Force the pitch argument slightly past +/-1 to exercise the clamp
    q.w *= 1.0000000000000002;
    const EulerAngles e = quad::toEuler(q);

    EXPECT_TRUE(quad::isFinite(e.roll) && quad::isFinite(e.pitch) && quad::isFinite(e.yaw));
    // asin is extremely sensitive at +/-1, so use a looser tolerance here
    EXPECT_NEAR(e.pitch, sign * quad::kPi / 2.0, 1e-6);
    // Roll and yaw are ambiguous at gimbal lock, but together they reproduce the attitude
    EXPECT_TRUE(QuatEquivalent(quad::fromEuler(e), quad::normalized(q), 1e-6));
  }
}

// ============================================================================
// Attitude integration
// ============================================================================

TEST(IntegrateTest, ConstantYawRate) {
  Quat q = Quat::identity();
  const Vec3 omega{0.0, 0.0, quad::degToRad(90.0)};
  for (int i = 0; i < 1000; ++i) {
    q = quad::integrate(q, omega, 0.001);
  }
  EXPECT_NEAR(quad::norm(q), 1.0, kTol);
  EXPECT_TRUE(QuatEquivalent(q, yaw(90.0), 1e-7));
}

TEST(IntegrateTest, ZeroRateAndZeroDtPreserveAttitude) {
  const Quat q = quad::fromEuler({0.3, -0.2, 1.0});
  EXPECT_TRUE(QuatEquivalent(quad::integrate(q, Vec3::zero(), 0.001), q));
  EXPECT_TRUE(QuatEquivalent(quad::integrate(q, Vec3{1.0, 2.0, 3.0}, 0.0), q));
}

TEST(IntegrateTest, TinyRateIsFiniteAndMatchesFirstOrder) {
  const Quat q = quad::integrate(Quat::identity(), Vec3{1e-12, 0.0, 0.0}, 1.0);
  EXPECT_TRUE(quad::isFinite(q));
  EXPECT_NEAR(q.x, 0.5e-12, 1e-15);
}

TEST(IntegrateTest, RateIsInBodyFrame) {
  // Start yawed 90 deg (body x points world East). Roll +90 deg about BODY x.
  // Body z (down) must end up pointing along world +x (North).
  Quat q = yaw(90.0);
  const Vec3 omega{quad::degToRad(90.0), 0.0, 0.0};
  for (int i = 0; i < 1000; ++i) {
    q = quad::integrate(q, omega, 0.001);
  }
  EXPECT_TRUE(Vec3Near(quad::rotate(q, Vec3{0.0, 0.0, 1.0}), {1.0, 0.0, 0.0}, 1e-7));
}

TEST(IntegrateTest, LargeStepStaysUnitNorm) {
  const Quat q = quad::integrate(Quat::identity(), Vec3{10.0, -4.0, 7.0}, 0.1);
  EXPECT_NEAR(quad::norm(q), 1.0, kTol);
}

TEST(IntegrateTest, NoNormDriftOverManySteps) {
  Quat q = Quat::identity();
  const Vec3 omega{0.3, -0.2, 0.5};
  for (int i = 0; i < 1000000; ++i) {
    q = quad::integrate(q, omega, 0.001);
  }
  EXPECT_NEAR(quad::norm(q), 1.0, 1e-12);
  EXPECT_TRUE(quad::isFinite(q));
}

}  // namespace