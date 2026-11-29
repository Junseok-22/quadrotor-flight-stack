// The controller gains in qr_ctrl_gains.h were designed (matlab/design_attitude.m)
// for a specific vehicle model. Fail if the sim's model has drifted from it.
#include <gtest/gtest.h>

#include "qr_ctrl_gains.h"
#include "qsim/quadrotor.hpp"

using namespace qsim;

TEST(DesignParams, GainsWereDesignedForTheSimModel) {
  const QuadParams p;
  EXPECT_FLOAT_EQ(QR_DESIGN_MASS, static_cast<float>(p.body.mass));
  EXPECT_FLOAT_EQ(QR_DESIGN_JXX, static_cast<float>(p.body.inertia(0, 0)));
  EXPECT_FLOAT_EQ(QR_DESIGN_JYY, static_cast<float>(p.body.inertia(1, 1)));
  EXPECT_FLOAT_EQ(QR_DESIGN_JZZ, static_cast<float>(p.body.inertia(2, 2)));
  EXPECT_FLOAT_EQ(QR_DESIGN_ARM, static_cast<float>(p.arm_length));
  EXPECT_FLOAT_EQ(QR_DESIGN_KF, static_cast<float>(p.k_thrust));
  EXPECT_FLOAT_EQ(QR_DESIGN_KM, static_cast<float>(p.k_moment));
  EXPECT_FLOAT_EQ(QR_DESIGN_TAU_M, static_cast<float>(p.motor_tau));
  EXPECT_FLOAT_EQ(QR_DESIGN_W_MAX, static_cast<float>(p.rotor_speed_max));
  EXPECT_FLOAT_EQ(QR_DESIGN_DRAG_ROT, static_cast<float>(p.drag_rotational));
}

TEST(DesignParams, GainArraysArePositive) {
  const float kp[3] = QR_RATE_KP, ki[3] = QR_RATE_KI, kd[3] = QR_RATE_KD, tf[3] = QR_RATE_TF;
  const float katt[3] = QR_ATT_KP;
  for (int i = 0; i < 3; ++i) {
    EXPECT_GT(kp[i], 0.0f);
    EXPECT_GT(ki[i], 0.0f);
    EXPECT_GE(kd[i], 0.0f);
    EXPECT_GT(katt[i], 0.0f);
    // A D term needs a filter slower than the 1 kHz loop's Nyquist rate.
    if (kd[i] > 0.0f) {
      EXPECT_GT(tf[i], 2.0f / QR_RATE_LOOP_HZ);
    }
  }
}
