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

#include <memory>

#include "gtest/gtest.h"
#include "unit_test/test_helper/evaluate_jacobian.h"

#include "g2o/core/eigen_types.h"
#include "g2o/core/jacobian_workspace.h"
#include "g2o/types/slam2d_addons/edge_line2d.h"
#include "g2o/types/slam2d_addons/line_2d.h"
#include "g2o/types/slam2d_addons/vertex_line2d.h"

// The angles of the two lines are close, but on both sides of +-pi
TEST(EdgeLine2D, ErrorIsNormalized) {
  auto l1 = std::make_shared<g2o::VertexLine2D>();
  l1->setEstimate(g2o::Line2D(g2o::Vector2(3.1, 1.)));
  auto l2 = std::make_shared<g2o::VertexLine2D>();
  l2->setEstimate(g2o::Line2D(g2o::Vector2(-3.1, 1.)));

  g2o::EdgeLine2D e;
  e.setVertex(0, l1);
  e.setVertex(1, l2);
  e.setMeasurement(g2o::Line2D(g2o::Vector2(0., 0.)));
  e.computeError();
  EXPECT_NEAR(0.0831853, e.error()(0), 1e-6);
  EXPECT_NEAR(0., e.error()(1), 1e-12);
}

TEST(EdgeLine2D, Jacobian) {
  auto l1 = std::make_shared<g2o::VertexLine2D>();
  l1->setId(0);
  auto l2 = std::make_shared<g2o::VertexLine2D>();
  l2->setId(1);
  g2o::EdgeLine2D e;
  e.setVertex(0, l1);
  e.setVertex(1, l2);

  g2o::JacobianWorkspace jacobianWorkspace;
  g2o::JacobianWorkspace numericJacobianWorkspace;
  for (int k = 0; k < 100; ++k) {
    // the angles are small enough for the error to not wrap around
    l1->setEstimate(g2o::Line2D(g2o::Vector2::Random()));
    l2->setEstimate(g2o::Line2D(g2o::Vector2::Random()));
    e.setMeasurement(g2o::Line2D(g2o::Vector2::Random()));
    g2o::evaluateJacobian(e, jacobianWorkspace, numericJacobianWorkspace);
  }
}
