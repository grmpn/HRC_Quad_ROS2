#include <gtest/gtest.h>
#include "hrc_motor_driver/motor_math.hpp"

TEST(Calibration, MirroredPositionVelocityEffortRoundTrips) {
  for (double sign : {-1.0, 1.0}) {
    hrc::Calibration cal{6.33, sign, 17.25};
    EXPECT_NEAR(cal.position(cal.rotor_position(-0.35)), -0.35, 1e-12);
    EXPECT_NEAR(cal.velocity(cal.rotor_velocity(1.2)), 1.2, 1e-12);
    EXPECT_NEAR(cal.effort(cal.rotor_effort(-2.5)), -2.5, 1e-12);
    EXPECT_NEAR(cal.rotor_gain(30), 30 / (6.33 * 6.33), 1e-12);
  }
}

TEST(TorqueBudget, DoesNotHideOpposingPDTerms) {
  EXPECT_DOUBLE_EQ(hrc::torque_scale(0, 2, 1, 0.1, 0.2, 5), 1);
  double scale = hrc::torque_scale(3, 30, 2, 1, -5, 5);
  EXPECT_NEAR(scale, 5.0 / 43, 1e-12);
  EXPECT_LE(scale * (3 + 30 + 10), 5);
}
