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

#include "Eigen/Geometry"
#include "gtest/gtest.h"
#include "unit_test/test_helper/allocate_optimizer.h"

#include "g2o/core/eigen_types.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/types/slam3d/parameter_se3_offset.h"
#include "g2o/types/slam3d/vertex_se3.h"
#include "g2o/types/slam3d_addons/edge_se3_line.h"
#include "g2o/types/slam3d_addons/line3d.h"
#include "g2o/types/slam3d_addons/vertex_line3d.h"

namespace {

g2o::Isometry3 createPose(const g2o::Vector3& translation, double angle,
                          const g2o::Vector3& axis) {
  g2o::Isometry3 result = g2o::Isometry3::Identity();
  result.linear() = g2o::AngleAxis(angle, axis.normalized()).toRotationMatrix();
  result.translation() = translation;
  return result;
}

g2o::Line3D createLine(const g2o::Vector3& point,
                       const g2o::Vector3& direction) {
  g2o::Vector6 cartesian;
  cartesian << point, direction;
  return g2o::Line3D::fromCartesian(cartesian);
}

/**
 * A pose observing lines by a sensor which is mounted with an offset
 */
class EdgeSE3Line3DTest : public ::testing::Test {
 protected:
  void SetUp() override {
    auto parameter = std::make_shared<g2o::ParameterSE3Offset>();
    parameter->setId(0);
    parameter->setParam(offset_);
    ASSERT_TRUE(optimizer_->addParameter(parameter));

    pose_ = std::make_shared<g2o::VertexSE3>();
    pose_->setId(0);
    pose_->setEstimate(true_pose_);
    ASSERT_TRUE(optimizer_->addVertex(pose_));

    const g2o::Line3D lines[] = {
        createLine(g2o::Vector3(0, 0, 5), g2o::Vector3(0, 1, 0)),
        createLine(g2o::Vector3(5, 0, 0), g2o::Vector3(0, 0, 1)),
        createLine(g2o::Vector3(0, 5, 1), g2o::Vector3(1, 0, 0.2))};
    int id = 1;
    for (const auto& line : lines) {
      auto vertex = std::make_shared<g2o::VertexLine3D>();
      vertex->setId(id++);
      vertex->setEstimate(line);
      vertex->setFixed(true);
      ASSERT_TRUE(optimizer_->addVertex(vertex));

      auto edge = std::make_shared<g2o::EdgeSE3Line3D>();
      edge->setVertex(0, pose_);
      edge->setVertex(1, vertex);
      edge->setParameterId(0, 0);
      edge->setMeasurement((true_pose_ * offset_).inverse() * line);
      ASSERT_TRUE(optimizer_->addEdge(edge));
    }
  }

  const g2o::Isometry3 offset_ =
      createPose(g2o::Vector3(0.3, -0.2, 0.5), 0.7, g2o::Vector3(1, 2, 3));
  const g2o::Isometry3 true_pose_ =
      createPose(g2o::Vector3(1, 0.5, -0.3), 0.4, g2o::Vector3(0, 1, 1));
  std::unique_ptr<g2o::SparseOptimizer> optimizer_ =
      g2o::internal::createOptimizerForTests();
  std::shared_ptr<g2o::VertexSE3> pose_;
};

}  // namespace

TEST_F(EdgeSE3Line3DTest, ErrorConsidersOffset) {
  ASSERT_TRUE(optimizer_->initializeOptimization());
  optimizer_->computeActiveErrors();
  EXPECT_NEAR(0., optimizer_->activeChi2(), 1e-12);
}

TEST_F(EdgeSE3Line3DTest, OptimizeWithOffset) {
  pose_->setEstimate(true_pose_ * createPose(g2o::Vector3(0.1, -0.1, 0.05), 0.1,
                                             g2o::Vector3(1, 0, 1)));
  ASSERT_TRUE(optimizer_->initializeOptimization());
  EXPECT_GT(optimizer_->optimize(20), 0);
  EXPECT_TRUE(pose_->estimate().isApprox(true_pose_, 1e-5));
}
