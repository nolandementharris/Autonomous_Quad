#include <gtest/gtest.h>

TEST(Smoke, IntegerArithmetic) {
  EXPECT_EQ(1 + 1, 2);
}

TEST(Smoke, FloatingPointComparison) {
  EXPECT_NEAR(0.1 + 0.2, 0.3, 1e-12);
}