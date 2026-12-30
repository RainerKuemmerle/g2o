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
#include <cstddef>
#include <memory>
#include <sstream>
#include <vector>

#include "gtest/gtest.h"
#include "unit_test/test_helper/evaluate_jacobian.h"
#include "unit_test/test_helper/random_state.h"
#include "unit_test/test_helper/typed_basic_tests.h"

#include "g2o/config.h"
#include "g2o/core/base_binary_edge.h"
#include "g2o/core/base_fixed_sized_edge.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/factory.h"
#include "g2o/core/io/io_format.h"
#include "g2o/core/jacobian_workspace.h"
#include "g2o/core/optimizable_graph.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/types/sba/edge_project_p2mc.h"
#include "g2o/types/sba/edge_project_p2sc.h"
#include "g2o/types/sba/edge_project_psi2uv.h"
#include "g2o/types/sba/edge_project_stereo_xyz.h"
#include "g2o/types/sba/edge_project_stereo_xyz_onlypose.h"
#include "g2o/types/sba/edge_project_xyz.h"
#include "g2o/types/sba/edge_project_xyz2uv.h"
#include "g2o/types/sba/edge_project_xyz_onlypose.h"
#include "g2o/types/sba/edge_sba_cam.h"
#include "g2o/types/sba/edge_sba_scale.h"
#include "g2o/types/sba/edge_se3_expmap.h"
#include "g2o/types/sba/parameter_cameraparameters.h"
#include "g2o/types/sba/vertex_cam.h"
#include "g2o/types/sba/vertex_se3_expmap.h"
#include "g2o/types/slam3d/vertex_pointxyz.h"

G2O_USE_TYPE_GROUP(slam3d);  // NOLINT
G2O_USE_TYPE_GROUP(sba);     // NOLINT
G2O_USE_TYPE_GROUP(expmap);  // NOLINT

namespace {
template <int VertexIndex, typename EdgeType>
void fillNumericJacobian(EdgeType& edge, g2o::JacobianWorkspace& workspace,
                         double step) {
  auto vertex = edge.template vertexXn<VertexIndex>();
  if (vertex->fixed()) return;

  using VertexType = typename EdgeType::template VertexXnType<VertexIndex>;
  using JacobianMap =
      typename EdgeType::template JacobianType<EdgeType::kDimension,
                                               VertexType::kDimension>;
  JacobianMap jacobian(workspace.workspaceForVertex(VertexIndex),
                       EdgeType::kDimension, VertexType::kDimension);

  g2o::VectorX perturbation(vertex->dimension());
  perturbation.setZero();
  g2o::VectorX::MapType perturbation_map(perturbation.data(),
                                         perturbation.size());

  for (int dimension = 0; dimension < vertex->dimension(); ++dimension) {
    vertex->push();
    perturbation[dimension] = step;
    vertex->oplus(perturbation_map);
    edge.computeError();
    auto error = edge.error();
    vertex->pop();

    vertex->push();
    perturbation[dimension] = -step;
    vertex->oplus(perturbation_map);
    edge.computeError();
    error -= edge.error();
    vertex->pop();

    perturbation[dimension] = 0.;
    jacobian.col(dimension) = error / (2. * step);
  }

  edge.computeError();
}

template <typename EdgeType>
void evaluateJacobianWithStep(EdgeType& edge,
                              g2o::JacobianWorkspace& analytic_workspace,
                              g2o::JacobianWorkspace& numeric_workspace,
                              double step,
                              const g2o::EpsilonFunction& epsilon) {
  analytic_workspace.updateSize(edge);
  analytic_workspace.allocate();

  edge.template BaseBinaryEdge<
      EdgeType::kDimension, typename EdgeType::Measurement,
      typename EdgeType::VertexXiType,
      typename EdgeType::VertexXjType>::linearizeOplus(analytic_workspace);

  fillNumericJacobian<0>(edge, numeric_workspace, step);
  fillNumericJacobian<1>(edge, numeric_workspace, step);

  for (int vertex_index = 0; vertex_index < 2; ++vertex_index) {
    const int num_elements =
        EdgeType::kDimension * (vertex_index == 0
                                    ? EdgeType::VertexXiType::kDimension
                                    : EdgeType::VertexXjType::kDimension);
    g2o::VectorX::ConstMapType numeric(
        numeric_workspace.workspaceForVertex(vertex_index), num_elements);
    g2o::VectorX::ConstMapType analytic(
        analytic_workspace.workspaceForVertex(vertex_index), num_elements);
    EXPECT_THAT(g2o::internal::print_wrap(analytic),
                g2o::internal::JacobianApproxEqual(
                    g2o::internal::print_wrap(numeric), epsilon));
  }
}
}  // namespace

template <>
struct g2o::internal::RandomValue<g2o::SBACam> {
  using Type = g2o::SBACam;
  static Type create() {
    g2o::SBACam result(g2o::Quaternion::UnitRandom(), g2o::Vector3::Random());
    return result;
  }
};

using SBAIoTypes = ::testing::Types<
    std::tuple<g2o::EdgeSE3Expmap>, std::tuple<g2o::EdgeSBAScale>,
    std::tuple<g2o::EdgeSBACam>, std::tuple<g2o::EdgeSE3ProjectXYZ>,
    std::tuple<g2o::EdgeSE3ProjectXYZOnlyPose>,
    std::tuple<g2o::EdgeStereoSE3ProjectXYZ>,
    std::tuple<g2o::EdgeStereoSE3ProjectXYZOnlyPose>,
    std::tuple<g2o::EdgeProjectP2SC>, std::tuple<g2o::EdgeProjectP2MC>>;
INSTANTIATE_TYPED_TEST_SUITE_P(SBA, FixedSizeEdgeBasicTests, SBAIoTypes,
                               g2o::internal::DefaultTypeNames);

TEST(SBA, EdgeSE3ExpmapJacobian) {
  auto v1 = std::make_shared<g2o::VertexSE3Expmap>();
  v1->setId(0);

  auto v2 = std::make_shared<g2o::VertexSE3Expmap>();
  v2->setId(1);

  g2o::EdgeSE3Expmap e;
  e.setVertex(0, v1);
  e.setVertex(1, v2);
  e.setInformation(g2o::EdgeSE3Expmap::InformationType::Identity());

  g2o::JacobianWorkspace jacobianWorkspace;
  g2o::JacobianWorkspace numericJacobianWorkspace;
  numericJacobianWorkspace.updateSize(e);
  numericJacobianWorkspace.allocate();

  for (int k = 0; k < 32; ++k) {
    v1->setEstimate(g2o::internal::RandomSE3Quat::create());
    v2->setEstimate(g2o::internal::RandomSE3Quat::create());
    e.setMeasurement(g2o::internal::RandomSE3Quat::create());

    evaluateJacobianWithStep(e, jacobianWorkspace, numericJacobianWorkspace,
                             1e-6,
                             [](const double, const double) { return 5e-3; });
  }
}

TEST(SBA, EdgeSE3ExpmapJacobianNearPi) {
  auto v1 = std::make_shared<g2o::VertexSE3Expmap>();
  v1->setId(0);

  auto v2 = std::make_shared<g2o::VertexSE3Expmap>();
  v2->setId(1);

  g2o::EdgeSE3Expmap e;
  e.setVertex(0, v1);
  e.setVertex(1, v2);
  e.setInformation(g2o::EdgeSE3Expmap::InformationType::Identity());

  const double theta = std::acos(-0.999999);
  const g2o::Vector3 axis = g2o::Vector3::UnitX();
  const g2o::Quaternion q = g2o::Quaternion(Eigen::AngleAxisd(theta, axis));
  v1->setEstimate(g2o::SE3Quat(q, g2o::Vector3(0.3, -0.2, 0.5)));
  v2->setEstimate(
      g2o::SE3Quat(g2o::Quaternion::Identity(), g2o::Vector3(0.7, -0.1, 0.4)));
  e.setMeasurement(
      g2o::SE3Quat(g2o::Quaternion(Eigen::AngleAxisd(theta * 0.9, axis)),
                   g2o::Vector3(-0.4, 0.6, 0.2)));

  g2o::JacobianWorkspace jacobianWorkspace;
  g2o::JacobianWorkspace numericJacobianWorkspace;
  numericJacobianWorkspace.updateSize(e);
  numericJacobianWorkspace.allocate();

  evaluateJacobianWithStep(e, jacobianWorkspace, numericJacobianWorkspace, 1e-6,
                           [](const double, const double) { return 5e-2; });

  const g2o::Vector6 log = v1->estimate().log();
  const g2o::Vector3 omega = log.head<3>();
  const double angle = omega.norm();

  // Near pi, the rotation log can be sign-ambiguous: omega and -omega encode
  // the same rotation. Validate the magnitude and axis alignment up to sign.
  EXPECT_NEAR(angle, theta, 1e-4);
  if (angle > 1e-12) {
    EXPECT_NEAR(std::abs(omega.normalized().dot(axis)), 1.0, 1e-6);
  }
}

TEST(SBA, EdgeSE3ExpmapJacobianOfErrorAngle) {
  auto v1 = std::make_shared<g2o::VertexSE3Expmap>();
  v1->setId(0);
  auto v2 = std::make_shared<g2o::VertexSE3Expmap>();
  v2->setId(1);

  g2o::EdgeSE3Expmap e;
  e.setVertex(0, v1);
  e.setVertex(1, v2);
  e.setInformation(g2o::EdgeSE3Expmap::InformationType::Identity());

  g2o::JacobianWorkspace jacobianWorkspace;
  g2o::JacobianWorkspace numericJacobianWorkspace;
  numericJacobianWorkspace.updateSize(e);
  numericJacobianWorkspace.allocate();

  const double pi = std::acos(-1.);
  const g2o::Vector3 axis = g2o::Vector3(1., -2., 3.).normalized();
  v1->setEstimate(
      g2o::SE3Quat(g2o::Quaternion::Identity(), g2o::Vector3(0.3, -0.2, 0.5)));
  v2->setEstimate(
      g2o::SE3Quat(g2o::Quaternion::Identity(), g2o::Vector3(0.7, -0.1, 0.4)));
  // The rotation of the error is the one of the measurement. The numeric
  // Jacobian is not defined at pi, since the sign of the logarithm changes.
  for (const double angle :
       {0., 1e-6, 1e-4, 1e-3, 4e-3, 5e-3, 0.1, pi - 1e-2, pi - 1e-4}) {
    SCOPED_TRACE(angle);
    e.setMeasurement(
        g2o::SE3Quat(g2o::Quaternion(Eigen::AngleAxisd(angle, axis)),
                     g2o::Vector3(-0.4, 0.6, 0.2)));
    e.computeError();
    EXPECT_NEAR(e.error().head<3>().norm(), angle, 1e-9);

    evaluateJacobianWithStep(e, jacobianWorkspace, numericJacobianWorkspace,
                             1e-6,
                             [](const double, const double) { return 1e-5; });
  }
}

TEST(SBA, EdgeSE3ExpmapHalfTurn) {
  auto v1 = std::make_shared<g2o::VertexSE3Expmap>();
  v1->setId(0);
  auto v2 = std::make_shared<g2o::VertexSE3Expmap>();
  v2->setId(1);

  g2o::EdgeSE3Expmap e;
  e.setVertex(0, v1);
  e.setVertex(1, v2);
  e.setInformation(g2o::EdgeSE3Expmap::InformationType::Identity());
  e.setMeasurement(g2o::SE3Quat(g2o::Quaternion(0., 0., 0., 1.),
                                g2o::Vector3(-0.4, 0.6, 0.2)));

  e.computeError();
  ASSERT_TRUE(e.error().allFinite());
  EXPECT_NEAR(e.error().head<3>().norm(), std::acos(-1.), 1e-12);

  g2o::JacobianWorkspace workspace;
  workspace.updateSize(e);
  workspace.allocate();
  e.BaseBinaryEdge::linearizeOplus(workspace);
  EXPECT_TRUE(e.jacobian(0).allFinite());
  EXPECT_TRUE(e.jacobian(1).allFinite());
}

namespace {
/**
 * Test fixture for storing values in addition to the estimate and measurement.
 */
class SBAAdditionalValuesIO : public testing::TestWithParam<g2o::io::Format> {
 protected:
  void SetUp() override {
    auto point = std::make_shared<g2o::VertexPointXYZ>();
    point->setId(0);
    graph_.addVertex(point);
    auto pose = std::make_shared<g2o::VertexSE3Expmap>();
    pose->setId(1);
    graph_.addVertex(pose);
  }

  //! save the graph and load it again
  void saveAndLoad() {
    std::stringstream buffer;
    ASSERT_TRUE(graph_.save(buffer, GetParam()));
    ASSERT_TRUE(loaded_.load(buffer, GetParam()));
  }

  //! add an edge with additional values, save, load, and compare the values
  template <typename EdgeType>
  void testEdge(const std::vector<double>& values) {
    auto edge = std::make_shared<EdgeType>();
    // The only pose edges are unary edges connected to the pose
    if (edge->vertices().size() == 1) {
      edge->setVertex(0, graph_.vertex(1));
    } else {
      edge->setVertex(0, graph_.vertex(0));
      edge->setVertex(1, graph_.vertex(1));
    }
    edge->setInformation(EdgeType::InformationType::Identity());
    ASSERT_TRUE(edge->setAdditionalValues(values));
    EXPECT_FALSE(edge->setAdditionalValues({1.}));
    ASSERT_TRUE(graph_.addEdge(edge));

    saveAndLoad();
    ASSERT_EQ(1, loaded_.edges().size());
    const auto* loaded =
        dynamic_cast<const EdgeType*>(loaded_.edges().begin()->get());
    ASSERT_NE(nullptr, loaded);
    EXPECT_EQ(values, loaded->additionalValues());
    EXPECT_EQ(edge->information(), loaded->information());
  }

  g2o::SparseOptimizer graph_;
  g2o::SparseOptimizer loaded_;
};
}  // namespace

TEST_P(SBAAdditionalValuesIO, EdgeSE3ProjectXYZ) {
  testEdge<g2o::EdgeSE3ProjectXYZ>({100, 200, 300, 400});
}

TEST_P(SBAAdditionalValuesIO, EdgeSE3ProjectXYZOnlyPose) {
  testEdge<g2o::EdgeSE3ProjectXYZOnlyPose>({1, 2, 3, 100, 200, 300, 400});
}

TEST_P(SBAAdditionalValuesIO, EdgeStereoSE3ProjectXYZ) {
  testEdge<g2o::EdgeStereoSE3ProjectXYZ>({100, 200, 300, 400, 500});
}

TEST_P(SBAAdditionalValuesIO, EdgeStereoSE3ProjectXYZOnlyPose) {
  testEdge<g2o::EdgeStereoSE3ProjectXYZOnlyPose>(
      {1, 2, 3, 100, 200, 300, 400, 500});
}

TEST_P(SBAAdditionalValuesIO, VertexCam) {
  g2o::SBACam cam(g2o::Quaternion::Identity(), g2o::Vector3(1, 2, 3));
  cam.setKcam(100, 200, 300, 400, 0.5);
  auto vertex = std::make_shared<g2o::VertexCam>();
  vertex->setId(2);
  vertex->setEstimate(cam);
  graph_.addVertex(vertex);

  // save() only considers vertices which are connected by an edge
  g2o::HyperGraph::VertexSet vertices = {vertex};
  std::stringstream buffer;
  ASSERT_TRUE(graph_.saveSubset(buffer, vertices, GetParam()));
  ASSERT_TRUE(loaded_.load(buffer, GetParam()));
  const auto loaded =
      std::dynamic_pointer_cast<g2o::VertexCam>(loaded_.vertex(2));
  ASSERT_NE(nullptr, loaded);
  EXPECT_TRUE(cam.Kcam.isApprox(loaded->estimate().Kcam));
  EXPECT_DOUBLE_EQ(cam.baseline, loaded->estimate().baseline);
  EXPECT_TRUE(cam.translation().isApprox(loaded->estimate().translation()));
  EXPECT_TRUE(cam.w2i.isApprox(loaded->estimate().w2i));
}

static const auto kFileFormats =
    testing::Values(g2o::io::Format::kG2O
#ifdef G2O_HAVE_JSON
                    ,
                    g2o::io::Format::kJson, g2o::io::Format::kBinary
#endif
    );
INSTANTIATE_TEST_SUITE_P(SBA, SBAAdditionalValuesIO, kFileFormats);

TEST(SBA, LoadCameraParametersOfOlderVersions) {
  // Version 2.3 did not store the parameters of the camera
  std::stringstream buffer(
      "VERTEX_TRACKXYZ 0 0 0 1\n"
      "VERTEX_SE3:EXPMAP 1 0 0 0 0 0 0 1\n"
      "VERTEX_CAM 2 1 2 3 0 0 0 1 100 200 300 400 0.5\n"
      "VERTEX_CAM 3 1 2 3 0 0 0 1\n"
      "EDGE_SE3_PROJECT_XYZ:EXPMAP 0 1 5 6 1 0 1 100 200 300 400\n"
      "EDGE_SE3_PROJECT_XYZ:EXPMAP 0 1 7 8 1 0 1\n"
      "EDGE_SE3_PROJECT_XYZ:EXPMAP 0 1 9 10 1 0 1 100 200\n");
  g2o::SparseOptimizer graph;
  ASSERT_TRUE(graph.load(buffer));

  const auto cam = std::dynamic_pointer_cast<g2o::VertexCam>(graph.vertex(2));
  ASSERT_NE(nullptr, cam);
  EXPECT_EQ(std::vector<double>({100, 200, 300, 400, 0.5}),
            cam->additionalValues());
  EXPECT_NE(nullptr, graph.vertex(3));

  // The edge with incomplete parameters is not loaded
  ASSERT_EQ(2, graph.edges().size());
  for (const auto& it : graph.edges()) {
    const auto* edge = dynamic_cast<const g2o::EdgeSE3ProjectXYZ*>(it.get());
    ASSERT_NE(nullptr, edge);
    const std::vector<double> expected =
        edge->measurement()(0) == 5.
            ? std::vector<double>{100, 200, 300, 400}
            : g2o::EdgeSE3ProjectXYZ().additionalValues();
    EXPECT_EQ(expected, edge->additionalValues());
  }
}

namespace {
/**
 * A camera of unit focal length, poses close to the identity and points in
 * front of them
 */
g2o::SE3Quat poseCloseToIdentity() {
  g2o::Vector6 update = 0.2 * g2o::Vector6::Random();
  return g2o::SE3Quat::exp(update);
}

g2o::Vector3 pointInFront() {
  return g2o::Vector3::Random() + g2o::Vector3(0., 0., 4.);
}

//! compare the Jacobians of an edge with the numeric ones of its base class
template <typename Base, typename EdgeType>
void compareWithNumericJacobians(EdgeType& e) {
  g2o::JacobianWorkspace workspace;
  workspace.updateSize(e);
  workspace.allocate();
  std::vector<g2o::MatrixX> analytic;
  analytic.reserve(e.vertices().size());
  e.Base::linearizeOplus(workspace);
  for (std::size_t i = 0; i < e.vertices().size(); ++i)
    analytic.emplace_back(e.jacobian(i));
  e.Base::linearizeOplus();
  for (std::size_t i = 0; i < e.vertices().size(); ++i)
    EXPECT_TRUE(analytic[i].isApprox(e.jacobian(i), 1e-5))
        << "vertex " << i << "\nanalytic\n"
        << analytic[i] << "\nnumeric\n"
        << e.jacobian(i);
}
}  // namespace

TEST(SBA, EdgeProjectXYZ2UVJacobian) {
  g2o::OptimizableGraph graph;
  auto camera =
      std::make_shared<g2o::CameraParameters>(1., g2o::Vector2(0.5, 0.5), 0.);
  camera->setId(0);
  graph.addParameter(camera);
  auto point = std::make_shared<g2o::VertexPointXYZ>();
  point->setId(0);
  graph.addVertex(point);
  auto pose = std::make_shared<g2o::VertexSE3Expmap>();
  pose->setId(1);
  graph.addVertex(pose);
  auto e = std::make_shared<g2o::EdgeProjectXYZ2UV>();
  e->setVertex(0, point);
  e->setVertex(1, pose);
  e->setParameterId(0, 0);
  ASSERT_TRUE(graph.addEdge(e));

  for (int k = 0; k < 100; ++k) {
    point->setEstimate(pointInFront());
    pose->setEstimate(poseCloseToIdentity());
    e->setMeasurement(g2o::Vector2::Random());
    compareWithNumericJacobians<g2o::BaseBinaryEdge<
        2, g2o::Vector2, g2o::VertexPointXYZ, g2o::VertexSE3Expmap>>(*e);
  }
}

TEST(SBA, EdgeProjectPSI2UVJacobian) {
  g2o::OptimizableGraph graph;
  auto camera =
      std::make_shared<g2o::CameraParameters>(1., g2o::Vector2(0.5, 0.5), 0.);
  camera->setId(0);
  graph.addParameter(camera);
  auto point = std::make_shared<g2o::VertexPointXYZ>();
  point->setId(0);
  graph.addVertex(point);
  auto pose = std::make_shared<g2o::VertexSE3Expmap>();
  pose->setId(1);
  graph.addVertex(pose);
  auto anchor = std::make_shared<g2o::VertexSE3Expmap>();
  anchor->setId(2);
  graph.addVertex(anchor);
  auto e = std::make_shared<g2o::EdgeProjectPSI2UV>();
  e->setVertex(0, point);
  e->setVertex(1, pose);
  e->setVertex(2, anchor);
  e->setParameterId(0, 0);
  ASSERT_TRUE(graph.addEdge(e));

  for (int k = 0; k < 100; ++k) {
    // inverse depth coordinates of a point in front of the anchor
    const g2o::Vector3 x = pointInFront();
    point->setEstimate(g2o::Vector3(x[0] / x[2], x[1] / x[2], 1. / x[2]));
    pose->setEstimate(poseCloseToIdentity());
    anchor->setEstimate(poseCloseToIdentity());
    e->setMeasurement(g2o::Vector2::Random());
    compareWithNumericJacobians<
        g2o::BaseFixedSizedEdge<2, g2o::Vector2, g2o::VertexPointXYZ,
                                g2o::VertexSE3Expmap, g2o::VertexSE3Expmap>>(
        *e);
  }
}
