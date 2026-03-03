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

#pragma once

#include <ocs2_core/Types.h>
#include <Eigen/Dense>

namespace ocs2::humanoid {

/**
 * Implements a quintic polynomial:
 *  y = c_5 * tau^5 + ... + c_1 * tau + c_0,
 *  where tau = (t - t0) / dt
 *
 * This provides C2 continuity (position, velocity, acceleration continuous)
 * when used with appropriate boundary conditions.
 */
class QuinticSpline {
 public:
  using Vector6 = Eigen::Matrix<scalar_t, 6, 1>;

  /** Default constructor creates a flat spline, y(t) = 0.0 */
  QuinticSpline();

  /**
   * Constructs a quintic spline with given coefficients.
   *
   * @param coefficients : spline coefficients [c_5, c_4, c_3, c_2, c_1, c_0]
   * @param t0 : start time of the spline.
   * @param dt : time normalization factor. The normalized time is 1.0 at t = t0 + dt
   */
  QuinticSpline(const Vector6& coefficients, scalar_t t0, scalar_t dt);

  /** returns y(t) */
  scalar_t position(scalar_t time) const;

  /** returns dy/dt(t) */
  scalar_t velocity(scalar_t time) const;

  /** returns d2y/dt2(t) */
  scalar_t acceleration(scalar_t time) const;

  /** returns d3y/dt3(t) */
  scalar_t jerk(scalar_t time) const;

 private:
  scalar_t normalizedTime(scalar_t t) const;

  /// Coefficients [c_5, c_4, c_3, c_2, c_1, c_0] for normalized time
  Vector6 c_;

  /// Start time of the spline
  scalar_t t0_;

  /// Spline time normalization
  scalar_t dt_;
};

}  // namespace ocs2::humanoid
