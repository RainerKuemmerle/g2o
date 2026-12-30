// g2o - General Graph Optimization
// Copyright (C) 2011 R. Kuemmerle, G. Grisetti, W. Burgard
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright
//   notice, this list of conditions and the following disclaimer in the
//   documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS
// IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
// TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
// TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
// LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
// NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#include <cmath>

#include "gtest/gtest.h"
#include "unit_test/test_helper/evaluate_jacobian.h"
#include "unit_test/test_helper/random_state.h"

#include "g2o/core/jacobian_workspace.h"
#include "g2o/core/optimizable_graph.h"
#include "g2o/types/sim3/sim3.h"
#include "g2o/types/sim3/types_seven_dof_expmap.h"

using namespace std;
using namespace g2o;
using namespace g2o::internal;

namespace {
static Sim3 randomSim3() {
  Isometry3 se3 = internal::randomIsometry3();
  Matrix3 r = se3.rotation();
  Vector3 t = se3.translation();
  return Sim3(r, t, 1.0);
}
}  // namespace

TEST(Sim3, EdgeSim3Jacobian) {
  auto v1 = std::make_shared<VertexSim3Expmap>();
  v1->setId(0);

  auto v2 = std::make_shared<VertexSim3Expmap>();
  v2->setId(1);

  EdgeSim3 e;
  e.setVertex(0, v1);
  e.setVertex(1, v2);
  e.setInformation(EdgeSim3::InformationType::Identity());

  JacobianWorkspace jacobianWorkspace;
  JacobianWorkspace numericJacobianWorkspace;
  numericJacobianWorkspace.updateSize(e);
  numericJacobianWorkspace.allocate();

  for (int k = 0; k < 1; ++k) {
    v1->setEstimate(randomSim3());
    v2->setEstimate(randomSim3());
    e.setMeasurement(randomSim3());

    evaluateJacobian(e, jacobianWorkspace, numericJacobianWorkspace);
  }
}

TEST(Sim3, HalfTurnLog) {
  const double pi = std::acos(-1.);
  const Sim3 pose(Quaternion(0., 0., 0., 1.), Vector3(1., 0., 2.), 1.);
  Vector7 expected;
  expected << 0., 0., pi, 0., -pi / 2., 2., 0.;

  const Vector7 tangent = pose.log();

  ASSERT_TRUE(tangent.allFinite());
  EXPECT_NEAR(0., (tangent - expected).norm(), 1e-12);
}

TEST(Sim3, LogRoundTrip) {
  const double pi = std::acos(-1.);
  const Vector3 axis = Vector3(1., -2., 3.).normalized();
  const Vector3 translation(.4, -.7, 1.2);
  for (const double scale : {1., 1. + 1e-7, .5, 2.}) {
    SCOPED_TRACE(scale);
    for (const double angle : {0., 1e-8, 1e-3, -.5, .5, pi - 1e-4, pi - 1e-7,
                               pi - 1e-9, pi, pi + 1e-9, pi + 1e-4}) {
      SCOPED_TRACE(angle);
      for (const double sign : {1., -1.}) {
        SCOPED_TRACE(sign);
        Sim3 pose(Quaternion::Identity(), translation, scale);
        pose.rotation() = Quaternion(Eigen::AngleAxisd(angle, axis));
        pose.rotation().coeffs() *= sign;

        const Vector7 tangent = pose.log();

        ASSERT_TRUE(tangent.allFinite());
        const Sim3 result(tangent);
        EXPECT_NEAR(0.,
                    (result.rotation().toRotationMatrix() -
                     pose.rotation().toRotationMatrix())
                        .norm(),
                    1e-11);
        EXPECT_NEAR(0., (result.translation() - translation).norm(), 1e-11);
        EXPECT_NEAR(scale, result.scale(), 1e-12);
      }
    }
  }
}
