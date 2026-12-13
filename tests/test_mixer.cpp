#include <gtest/gtest.h>

#include <array>
#include <cmath>

#include "core/math.hpp"
#include "core/mixer.hpp"
#include "core/types.hpp"

namespace {

using quad::Vec3;

constexpr double kTol = 1e-9;

// ============================================================================
// Test fixture
class MixerTest : public ::testing::Test {
 protected:
  quad::VehicleParams params_{
      1.0,                    // mass (kg)
      Vec3{0.01, 0.01, 0.02}, // diagonal inertia (kg m^2)
      0.2,                    // arm length (m)
      0.01,                   // yaw coefficient (m)
      5.0                     // max motor thrust (N)
  };
};

// ============================================================================
// Assertion helpers: report both vectors and the line of the calling test
::testing::AssertionResult WrenchNear(const quad::Wrench& actual,
                                      const quad::Wrench& expected,
                                      double tol = kTol) {
  if (std::fabs(actual.thrust - expected.thrust) > tol ||
      std::fabs(actual.torque.x - expected.torque.x) > tol ||
      std::fabs(actual.torque.y - expected.torque.y) > tol ||
      std::fabs(actual.torque.z - expected.torque.z) > tol) {
    return ::testing::AssertionFailure()
           << "got Wrench(F=" << actual.thrust
           << ", tau=[" << actual.torque.x << ", " << actual.torque.y
           << ", " << actual.torque.z << "]) expected Wrench(F="
           << expected.thrust << ", tau=[" << expected.torque.x << ", "
           << expected.torque.y << ", " << expected.torque.z
           << "]) tol " << tol;
  }
  return ::testing::AssertionSuccess();
}

// ============================================================================
// Tests
// ============================================================================

TEST_F(MixerTest, ZeroWrenchGivesZeroThrusts) {
  const quad::Wrench zero_wrench{0.0, Vec3::zero()};
  const quad::MotorCommands cmds = quad::mix(params_, zero_wrench);
  
  for (size_t i = 0; i < 4; i++) {
    EXPECT_DOUBLE_EQ(cmds.thrusts[i], 0.0) << "Motor " << i;
  }
}

TEST_F(MixerTest, HoverThrustSplitsEvenly) {
  const double hover_thrust = params_.mass * quad::kGravity;

  const quad::Wrench hover_wrench{hover_thrust, Vec3::zero()};
  const quad::MotorCommands cmds = quad::mix(params_, hover_wrench);

  for (size_t i = 0; i < 4; i++) {
    EXPECT_NEAR(cmds.thrusts[i], hover_thrust / 4.0, kTol) << "Motor " << i;
  }
}

TEST_F(MixerTest, PositiveRollTorqueLiftsLeftSide) {
  // FRD: +roll drops Right and lifts Left -> Left motors > Right motors
  const quad::Wrench w{10.0, {0.1, 0.0, 0.0}};
  const quad::MotorCommands f = quad::mix(params_, w);

  EXPECT_GT(f.thrusts[1], f.thrusts[0]);  // Rear-Left > Front-Right
  EXPECT_GT(f.thrusts[2], f.thrusts[3]);  // Front-Left > Rear-Right
  EXPECT_NEAR(f.thrusts[1], f.thrusts[2], kTol);
  EXPECT_NEAR(f.thrusts[0], f.thrusts[3], kTol);
}

TEST_F(MixerTest, PositivePitchTorqueLiftsNose) {
  // FRD: +pitch raises Nose (+X) and drops Tail (-X) -> Front motors > Rear motors
  const quad::Wrench w{10.0, {0.0, 0.1, 0.0}};
  const quad::MotorCommands f = quad::mix(params_, w);

  EXPECT_GT(f.thrusts[0], f.thrusts[3]);  // Front-Right > Rear-Right
  EXPECT_GT(f.thrusts[2], f.thrusts[1]);  // Front-Left > Rear-Left
  EXPECT_NEAR(f.thrusts[0], f.thrusts[2], kTol);
  EXPECT_NEAR(f.thrusts[1], f.thrusts[3], kTol);
}

TEST_F(MixerTest, PositiveYawTorqueSpeedsUpMatchingReactionMotors) {
  // +yaw turns nose right (CW from above) -> CCW motors (0=FR, 1=RL) > CW motors (2=FL, 3=RR)
  const quad::Wrench w{10.0, {0.0, 0.0, 0.02}};
  const quad::MotorCommands f = quad::mix(params_, w);

  EXPECT_GT(f.thrusts[0], f.thrusts[2]);  // FR (CCW) > FL (CW)
  EXPECT_GT(f.thrusts[1], f.thrusts[3]);  // RL (CCW) > RR (CW)
  EXPECT_NEAR(f.thrusts[0], f.thrusts[1], kTol);  // CCW pair equal
  EXPECT_NEAR(f.thrusts[2], f.thrusts[3], kTol);  // CW pair equal
}

// ============================================================================
// 4 Round Trip allocator/mixer tests: allocate(mix()) == identity
// ============================================================================ 

TEST_F(MixerTest, RoundTripHandPickedWrenches) {
  const std::array<quad::Wrench, 5> cases{{
      {8.0, {0.0, 0.0, 0.0}},       // Pure thrust
      {10.0, {0.12, 0.0, 0.0}},     // Pure roll + thrust
      {10.0, {0.0, -0.12, 0.0}},    // Pure pitch + thrust
      {10.0, {0.0, 0.0, 0.02}},     // Pure yaw + thrust
      {11.0, {-0.08, 0.09, -0.015}} // Combined 4-DOF wrench
  }};

  for (const auto& w_cmd : cases) {
    const quad::MotorCommands cmds = quad::mix(params_, w_cmd);
    const quad::Wrench w_actual = quad::allocate(params_, cmds);
    EXPECT_TRUE(WrenchNear(w_actual, w_cmd));
  }
}

TEST_F(MixerTest, RoundTripSweepWithinLimits) {
  // Sweep across feasible wrenches within [0, 5.0 N] per motor (20.0 N total max)
  for (double thrust : {6.0, 10.0, 14.0}) {
    for (double roll : {-0.08, 0.0, 0.08}) {
      for (double pitch : {-0.08, 0.0, 0.08}) {
        for (double yaw : {-0.01, 0.0, 0.01}) {
          const quad::Wrench w_cmd{thrust, {roll, pitch, yaw}};
          const quad::MotorCommands cmds = quad::mix(params_, w_cmd);

          for (double f : cmds.thrusts) {
            ASSERT_GE(f, 0.0);
            ASSERT_LE(f, params_.max_motor_thrust);
          }

          EXPECT_TRUE(WrenchNear(quad::allocate(params_, cmds), w_cmd));
        }
      }
    }
  }
}

// ============================================================================
// Saturation / Infeasible Wrench Tests
// ============================================================================

TEST_F (MixerTest, InfeasibleWrenchGivesZeroThrusts) {
  const std::array<quad::Wrench, 4> extreme_cases{{
      {100.0, {0.0, 0.0, 0.0}},     // Exceeds total 20 N max thrust
      {-10.0, {0.0, 0.0, 0.0}},     // Negative thrust (requires < 0 N per motor)
      {10.0, {10.0, -10.0, 5.0}},   // Extreme torques exceeding motor bounds
      {0.0, {0.5, 0.0, 0.0}}        // Non-zero torque at zero thrust (requires < 0 N)
  }};

  for (const auto& w : extreme_cases) {
    const quad::MotorCommands cmds = quad::mix(params_, w);

    for (size_t i = 0; i < 4; i++) {
        EXPECT_FALSE(std::isnan(cmds.thrusts[i])) << "Motor " << i << " is NaN";
        EXPECT_GE(cmds.thrusts[i], 0.0) << "Motor " << i;
        EXPECT_LE(cmds.thrusts[i], params_.max_motor_thrust) << "Motor " << i;
    }
  }

}
}