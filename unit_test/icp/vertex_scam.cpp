// g2o - General Graph Optimization
// Copyright (C) 2026 R. Kuemmerle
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
#include <vector>

#include "gtest/gtest.h"
#include "unit_test/test_helper/allocate_optimizer.h"

#include "g2o/core/eigen_types.h"
#include "g2o/core/optimizable_graph.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/types/icp/edge_gicp.h"
#include "g2o/types/icp/types_icp.h"
#include "g2o/types/slam3d/vertex_pointxyz.h"
#include "g2o/types/slam3d/vertex_se3.h"

using namespace g2o;  // NOLINT

namespace {

Isometry3 testPose() {
  Isometry3 pose = Isometry3::Identity();
  pose.translate(Vector3(0.3, -0.2, 0.1));
  pose.rotate(AngleAxis(0.2, Vector3(1., 2., 3.).normalized()));
  return pose;
}

// the transformations of the camera have to match its estimate
void expectUpToDate(const VertexSCam& cam) {
  VertexSCam reference;
  reference.setEstimate(cam.estimate());
  reference.setAll();
  EXPECT_TRUE(cam.w2n.isApprox(reference.w2n));
  EXPECT_TRUE(cam.w2i.isApprox(reference.w2i));
  EXPECT_TRUE(cam.dRdx.isApprox(reference.dRdx));
  EXPECT_TRUE(cam.dRdy.isApprox(reference.dRdy));
  EXPECT_TRUE(cam.dRdz.isApprox(reference.dRdz));
}

}  // namespace

TEST(IcpSCam, TransformsFollowTheEstimate) {
  VertexSCam::setKcam(500, 500, 320, 240, 0.075);
  VertexSCam cam;
  OptimizableGraph::Vertex& base = cam;

  cam.setEstimate(testPose());
  expectUpToDate(cam);
  ASSERT_TRUE(
      base.setEstimateData(std::vector<double>{1., 2., 3., 0., 0., 0., 1.}));
  expectUpToDate(cam);

  VectorX update = VectorX::Constant(6, 0.05);
  cam.push();
  cam.oplus(VectorX::MapType(update.data(), update.size()));
  expectUpToDate(cam);
  cam.pop();
  expectUpToDate(cam);

  std::vector<double> data;
  ASSERT_TRUE(cam.getEstimateData(data));
  data[0] += 1.;
  ASSERT_TRUE(cam.setEstimateData(data));
  expectUpToDate(cam);

  ASSERT_TRUE(cam.getMinimalEstimateData(data));
  data[1] += 1.;
  ASSERT_TRUE(cam.setMinimalEstimateData(data));
  expectUpToDate(cam);
}

TEST(IcpSCam, OptimizeCamera) {
  VertexSCam::setKcam(500, 500, 320, 240, 0.075);
  std::unique_ptr<SparseOptimizer> optimizer =
      internal::createLmOptimizerForTests();

  const Isometry3 true_pose = testPose();
  VertexSCam true_cam;
  true_cam.setEstimate(true_pose);
  true_cam.setAll();

  auto cam = std::make_shared<VertexSCam>();
  cam->setId(0);
  Isometry3 disturbed = true_pose;
  disturbed.translate(Vector3(0.2, -0.1, 0.15));
  disturbed.rotate(AngleAxis(0.05, Vector3::UnitY()));
  cam->setEstimate(disturbed);
  cam->setAll();
  optimizer->addVertex(cam);

  int id = 1;
  for (int x = -1; x <= 1; ++x) {
    for (int y = -1; y <= 1; ++y) {
      auto point = std::make_shared<VertexPointXYZ>();
      point->setId(id++);
      point->setFixed(true);
      point->setEstimate(true_pose * Vector3(x, y, 4. + 0.5 * x * y));
      optimizer->addVertex(point);

      Vector3 measurement;
      true_cam.mapPoint(measurement, point->estimate());
      auto edge = std::make_shared<EdgeXyzVsc>();
      edge->setVertex(0, point);
      edge->setVertex(1, cam);
      edge->setMeasurement(measurement);
      edge->setInformation(Matrix3::Identity());
      optimizer->addEdge(edge);
    }
  }

  ASSERT_TRUE(optimizer->initializeOptimization());
  optimizer->optimize(20);
  optimizer->computeActiveErrors();

  EXPECT_NEAR(optimizer->activeChi2(), 0., 1e-6);
  EXPECT_TRUE(cam->estimate().isApprox(true_pose, 1e-6));
  expectUpToDate(*cam);
}

TEST(IcpSCam, UpdateMatchesVertexSE3) {
  VertexSCam cam;
  VertexSE3 pose;
  cam.setEstimate(testPose());
  pose.setEstimate(testPose());
  VectorX update = VectorX::Constant(6, 0.05);
  cam.oplus(VectorX::MapType(update.data(), update.size()));
  pose.oplus(VectorX::MapType(update.data(), update.size()));
  EXPECT_TRUE(cam.estimate().isApprox(pose.estimate()));
}

TEST(IcpSCam, GicpEdgeJacobian) {
  auto cam0 = std::make_shared<VertexSCam>();
  auto cam1 = std::make_shared<VertexSCam>();
  cam1->setEstimate(testPose());
  auto pose0 = std::make_shared<VertexSE3>();
  auto pose1 = std::make_shared<VertexSE3>();
  pose1->setEstimate(testPose());

  EdgeGICP measurement;
  measurement.pos0 = Vector3(1., 2., 3.);
  measurement.pos1 = Vector3(0.5, -1., 2.);
  measurement.normal0 = measurement.normal1 = Vector3::UnitZ();

  EdgeVVGicpSCam edge;
  edge.setVertex(0, cam0);
  edge.setVertex(1, cam1);
  edge.setMeasurement(measurement);
  edge.computeError();
  edge.computeJacobians();

  EdgeVVGicp reference;
  reference.setVertex(0, pose0);
  reference.setVertex(1, pose1);
  reference.setMeasurement(measurement);
  reference.computeError();
  reference.computeJacobians();

  EXPECT_TRUE(edge.error().isApprox(reference.error()));
  for (int i = 0; i < 2; ++i)
    EXPECT_TRUE(edge.jacobian(i).isApprox(reference.jacobian(i)));
}
