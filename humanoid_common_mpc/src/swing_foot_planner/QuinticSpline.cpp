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

#include "humanoid_common_mpc/swing_foot_planner/QuinticSpline.h"

namespace ocs2::humanoid {

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
QuinticSpline::QuinticSpline() : c_(Vector6::Zero()), t0_(-1e30), dt_(2e30) {}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
QuinticSpline::QuinticSpline(const Vector6& coefficients, scalar_t t0, scalar_t dt)
    : c_(coefficients), t0_(t0), dt_(dt) {}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t QuinticSpline::position(scalar_t time) const {
  const scalar_t tau1 = normalizedTime(time);
  const scalar_t tau2 = tau1 * tau1;
  const scalar_t tau3 = tau2 * tau1;
  const scalar_t tau4 = tau3 * tau1;
  const scalar_t tau5 = tau4 * tau1;
  return c_[0] * tau5 + c_[1] * tau4 + c_[2] * tau3 + c_[3] * tau2 + c_[4] * tau1 + c_[5];
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t QuinticSpline::velocity(scalar_t time) const {
  const scalar_t tau1 = normalizedTime(time);
  const scalar_t tau2 = tau1 * tau1;
  const scalar_t tau3 = tau2 * tau1;
  const scalar_t tau4 = tau3 * tau1;
  return (c_[0] * 5.0 * tau4 + c_[1] * 4.0 * tau3 + c_[2] * 3.0 * tau2 + c_[3] * 2.0 * tau1 + c_[4]) / dt_;
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t QuinticSpline::acceleration(scalar_t time) const {
  const scalar_t tau1 = normalizedTime(time);
  const scalar_t tau2 = tau1 * tau1;
  const scalar_t tau3 = tau2 * tau1;
  return (c_[0] * 20.0 * tau3 + c_[1] * 12.0 * tau2 + c_[2] * 6.0 * tau1 + c_[3] * 2.0) / (dt_ * dt_);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t QuinticSpline::jerk(scalar_t time) const {
  const scalar_t tau1 = normalizedTime(time);
  const scalar_t tau2 = tau1 * tau1;
  return (c_[0] * 60.0 * tau2 + c_[1] * 24.0 * tau1 + c_[2] * 6.0) / (dt_ * dt_ * dt_);
}

/******************************************************************************************************/
/******************************************************************************************************/
/******************************************************************************************************/
scalar_t QuinticSpline::normalizedTime(scalar_t t) const {
  return (t - t0_) / dt_;
}

}  // namespace ocs2::humanoid
