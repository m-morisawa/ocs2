/******************************************************************************
Copyright (c) 2025, Manuel Yves Galliker. All rights reserved.
Copyright (c) 2024, 1X Technologies. All rights reserved.

Redistribution and use in source and binary forms, with or without
modification, are permitted provided that the following conditions are met:

* Redistributions of source code must retain the above copyright notice, this
  list of conditions and the following disclaimer.

* Redistributions in binary form must reproduce the above copyright notice,
  this list of conditions and the following disclaimer in the documentation
  and/or other materials provided with the distribution.

* Neither the name of the copyright holder nor the names of its
  contributors may be used to endorse or promote products derived from
  this software without specific prior written permission.

THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
******************************************************************************/

#include "humanoid_common_mpc/swing_foot_planner/QuinticSplineCpg.h"

#include <cassert>
#include <Eigen/Dense>

namespace ocs2::humanoid {

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
QuinticSplineCpg::QuinticSplineCpg(Node liftOff, scalar_t midHeight, Node touchDown)
    : midTime_((liftOff.time + touchDown.time) / 2.0) {
  computeSplineCoefficients(liftOff, midHeight, touchDown);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
void QuinticSplineCpg::computeSplineCoefficients(const Node& liftOff, scalar_t midHeight, const Node& touchDown) {
  assert(liftOff.time < touchDown.time);

  // Time intervals
  const scalar_t dt1 = midTime_ - liftOff.time;
  const scalar_t dt2 = touchDown.time - midTime_;

  // Boundary conditions
  const scalar_t p0 = liftOff.position;
  const scalar_t v0 = liftOff.velocity;
  const scalar_t pm = midHeight;
  const scalar_t vm = 0.0;  // Zero velocity at midpoint
  const scalar_t p1 = touchDown.position;
  const scalar_t v1 = touchDown.velocity;

  // Build 12x12 linear system: A * x = b
  // x = [c5_L, c4_L, c3_L, c2_L, c1_L, c0_L, c5_R, c4_R, c3_R, c2_R, c1_R, c0_R]
  Eigen::Matrix<scalar_t, 12, 12> A = Eigen::Matrix<scalar_t, 12, 12>::Zero();
  Eigen::Matrix<scalar_t, 12, 1> b = Eigen::Matrix<scalar_t, 12, 1>::Zero();

  int row = 0;

  // === LEFT SPLINE (liftOff to mid) ===
  // Constraint 1: Position at start (tau=0): c0 = p0
  A(row, 5) = 1.0;
  b(row) = p0;
  row++;

  // Constraint 2: Position at end (tau=1): c5 + c4 + c3 + c2 + c1 + c0 = pm
  A(row, 0) = 1.0;
  A(row, 1) = 1.0;
  A(row, 2) = 1.0;
  A(row, 3) = 1.0;
  A(row, 4) = 1.0;
  A(row, 5) = 1.0;
  b(row) = pm;
  row++;

  // Constraint 3: Velocity at start (tau=0): c1 / dt1 = v0 => c1 = v0 * dt1
  A(row, 4) = 1.0;
  b(row) = v0 * dt1;
  row++;

  // Constraint 4: Velocity at end (tau=1): (5*c5 + 4*c4 + 3*c3 + 2*c2 + c1) / dt1 = vm => ... = vm * dt1
  A(row, 0) = 5.0;
  A(row, 1) = 4.0;
  A(row, 2) = 3.0;
  A(row, 3) = 2.0;
  A(row, 4) = 1.0;
  b(row) = vm * dt1;
  row++;

  // Constraint 5: Acceleration at start (tau=0): 2*c2 / dt1^2 = 0 => c2 = 0
  A(row, 3) = 2.0;
  b(row) = 0.0;
  row++;

  // === RIGHT SPLINE (mid to touchDown) ===
  // Constraint 6: Position at start (tau=0): c0 = pm
  A(row, 11) = 1.0;
  b(row) = pm;
  row++;

  // Constraint 7: Position at end (tau=1): c5 + c4 + c3 + c2 + c1 + c0 = p1
  A(row, 6) = 1.0;
  A(row, 7) = 1.0;
  A(row, 8) = 1.0;
  A(row, 9) = 1.0;
  A(row, 10) = 1.0;
  A(row, 11) = 1.0;
  b(row) = p1;
  row++;

  // Constraint 8: Velocity at start (tau=0): c1 / dt2 = vm => c1 = vm * dt2
  A(row, 10) = 1.0;
  b(row) = vm * dt2;
  row++;

  // Constraint 9: Velocity at end (tau=1): (5*c5 + 4*c4 + 3*c3 + 2*c2 + c1) / dt2 = v1
  A(row, 6) = 5.0;
  A(row, 7) = 4.0;
  A(row, 8) = 3.0;
  A(row, 9) = 2.0;
  A(row, 10) = 1.0;
  b(row) = v1 * dt2;
  row++;

  // Constraint 10: Acceleration at end (tau=1): (20*c5 + 12*c4 + 6*c3 + 2*c2) / dt2^2 = 0
  A(row, 6) = 20.0;
  A(row, 7) = 12.0;
  A(row, 8) = 6.0;
  A(row, 9) = 2.0;
  b(row) = 0.0;
  row++;

  // === CONTINUITY CONDITIONS AT MIDPOINT ===
  // Constraint 11: Acceleration continuity
  // Left spline at tau=1: (20*c5_L + 12*c4_L + 6*c3_L + 2*c2_L) / dt1^2
  // Right spline at tau=0: 2*c2_R / dt2^2
  // => (20*c5_L + 12*c4_L + 6*c3_L + 2*c2_L) / dt1^2 = 2*c2_R / dt2^2
  const scalar_t scaling_acc = (dt1 / dt2) * (dt1 / dt2);
  A(row, 0) = 20.0;
  A(row, 1) = 12.0;
  A(row, 2) = 6.0;
  A(row, 3) = 2.0;
  A(row, 9) = -2.0 * scaling_acc;
  b(row) = 0.0;
  row++;

  // Constraint 12: Jerk continuity
  // Left spline at tau=1: (60*c5_L + 24*c4_L + 6*c3_L) / dt1^3
  // Right spline at tau=0: 6*c3_R / dt2^3
  // => (60*c5_L + 24*c4_L + 6*c3_L) / dt1^3 = 6*c3_R / dt2^3
  const scalar_t scaling_jerk = (dt1 / dt2) * (dt1 / dt2) * (dt1 / dt2);
  A(row, 0) = 60.0;
  A(row, 1) = 24.0;
  A(row, 2) = 6.0;
  A(row, 8) = -6.0 * scaling_jerk;
  b(row) = 0.0;
  row++;

  assert(row == 12);

  // Solve the linear system
  Eigen::Matrix<scalar_t, 12, 1> x = A.fullPivLu().solve(b);

  // Extract coefficients for each spline
  QuinticSpline::Vector6 coef_left, coef_right;
  coef_left << x[0], x[1], x[2], x[3], x[4], x[5];
  coef_right << x[6], x[7], x[8], x[9], x[10], x[11];

  leftSpline_ = QuinticSpline(coef_left, liftOff.time, dt1);
  rightSpline_ = QuinticSpline(coef_right, midTime_, dt2);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t QuinticSplineCpg::position(scalar_t time) const {
  return (time < midTime_) ? leftSpline_.position(time) : rightSpline_.position(time);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t QuinticSplineCpg::velocity(scalar_t time) const {
  return (time < midTime_) ? leftSpline_.velocity(time) : rightSpline_.velocity(time);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t QuinticSplineCpg::acceleration(scalar_t time) const {
  return (time < midTime_) ? leftSpline_.acceleration(time) : rightSpline_.acceleration(time);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t QuinticSplineCpg::jerk(scalar_t time) const {
  return (time < midTime_) ? leftSpline_.jerk(time) : rightSpline_.jerk(time);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t QuinticSplineCpg::startTimeDerivative(scalar_t time) const {
  // Numerical approximation for sensitivity
  // This is used for MPC gradients but is less critical for trajectory smoothness
  const scalar_t eps = 1e-6;
  QuinticSplineCpg perturbed(
      Node{time - eps, position(time - eps), velocity(time - eps)},
      position(midTime_),
      Node{midTime_ + (midTime_ - (time - eps)), position(midTime_), 0.0}
  );
  return (position(time) - perturbed.position(time)) / eps;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t QuinticSplineCpg::finalTimeDerivative(scalar_t time) const {
  // Numerical approximation for sensitivity
  const scalar_t eps = 1e-6;
  QuinticSplineCpg perturbed(
      Node{time - eps, position(time - eps), velocity(time - eps)},
      position(midTime_),
      Node{midTime_ + (midTime_ - (time - eps)) + eps, position(midTime_), 0.0}
  );
  return (perturbed.position(time) - position(time)) / eps;
}

}  // namespace ocs2::humanoid
