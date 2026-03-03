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

#include "humanoid_common_mpc/swing_foot_planner/QuinticSpline.h"

namespace ocs2::humanoid {

/**
 * A swing phase generator using two quintic splines with C2 continuity.
 *
 * This trajectory ensures:
 * - Position continuous everywhere
 * - Velocity continuous everywhere
 * - Acceleration continuous everywhere (C2 continuity)
 * - Acceleration = 0 at start and end
 *
 * The trajectory passes through:
 *   liftOff -> midPoint (at midHeight with zero velocity) -> touchDown
 */
class QuinticSplineCpg {
 public:
  struct Node {
    scalar_t time;
    scalar_t position;
    scalar_t velocity;
  };

  /**
   * Constructs a C2-continuous swing trajectory.
   *
   * @param liftOff : start node with time, position, velocity
   * @param midHeight : desired height at the middle of the trajectory (zero velocity)
   * @param touchDown : end node with time, position, velocity
   */
  QuinticSplineCpg(Node liftOff, scalar_t midHeight, Node touchDown);

  scalar_t position(scalar_t time) const;

  scalar_t velocity(scalar_t time) const;

  scalar_t acceleration(scalar_t time) const;

  scalar_t jerk(scalar_t time) const;

  scalar_t startTimeDerivative(scalar_t time) const;

  scalar_t finalTimeDerivative(scalar_t time) const;

 private:
  void computeSplineCoefficients(const Node& liftOff, scalar_t midHeight, const Node& touchDown);

  scalar_t midTime_;
  QuinticSpline leftSpline_;
  QuinticSpline rightSpline_;
};

}  // namespace ocs2::humanoid
