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
#include <vector>

#include "gtest/gtest.h"
#include "unit_test/test_helper/evaluate_jacobian.h"
#include "unit_test/test_helper/random_state.h"

#include "g2o/autodiff/autodiff.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/jacobian_workspace.h"
#include "g2o/core/optimizable_graph.h"
#include "g2o/stuff/misc.h"
#include "g2o/types/slam3d/dquat2mat.h"
#include "g2o/types/slam3d/edge_pointxyz.h"
#include "g2o/types/slam3d/edge_se3.h"
#include "g2o/types/slam3d/edge_se3_lotsofxyz.h"
#include "g2o/types/slam3d/edge_se3_offset.h"
#include "g2o/types/slam3d/edge_se3_pointxyz.h"
#include "g2o/types/slam3d/edge_se3_pointxyz_depth.h"
#include "g2o/types/slam3d/edge_se3_pointxyz_disparity.h"
#include "g2o/types/slam3d/edge_se3_prior.h"
#include "g2o/types/slam3d/edge_se3_xyzprior.h"
#include "g2o/types/slam3d/parameter_camera.h"

namespace {
auto depth_epsilon = [](const double x, const double y) {
  constexpr int64_t kUlp = 900000000000;
  return std::max(
      2e-4, std::numeric_limits<double>::epsilon() * std::abs(x + y) * kUlp);
};

auto conservative_depth_epsilon = [](const double x, const double y) {
  return std::max(0.01, depth_epsilon(x, y));
};

/**
 * Sample a point which is not close to the plane through the center of the
 * camera. The projection divides by the depth, the numeric Jacobian is
 * dominated by noise there.
 */
g2o::Vector3 randomPointWithDepth(const g2o::Isometry3& camera) {
  constexpr double kMinDepth = 0.01;
  const g2o::Isometry3 worldToCamera = camera.inverse();
  g2o::Vector3 point;
  do {
    point = g2o::Vector3::Random();
  } while (std::abs((worldToCamera * point).z()) < kMinDepth);
  return point;
}
}  // namespace

using namespace g2o;            // NOLINT
using namespace g2o::internal;  // NOLINT

TEST(Slam3D, EdgeSE3Jacobian) {
  auto v1 = std::make_shared<VertexSE3>();
  v1->setId(0);

  auto v2 = std::make_shared<VertexSE3>();
  v2->setId(1);

  EdgeSE3 e;
  e.setVertex(0, v1);
  e.setVertex(1, v2);
  e.setInformation(EdgeSE3::InformationType::Identity());

  JacobianWorkspace jacobianWorkspace;
  JacobianWorkspace numericJacobianWorkspace;
  numericJacobianWorkspace.updateSize(e);
  numericJacobianWorkspace.allocate();

  for (int k = 0; k < 10000; ++k) {
    v1->setEstimate(internal::randomIsometry3());
    v2->setEstimate(internal::randomIsometry3());
    e.setMeasurement(internal::randomIsometry3());

    evaluateJacobian(e, jacobianWorkspace, numericJacobianWorkspace);
  }
}

TEST(Slam3D, EdgeSE3PriorJacobian) {
  OptimizableGraph graph;

  auto v1 = std::make_shared<VertexSE3>();
  v1->setId(0);
  graph.addVertex(v1);

  auto paramOffset = std::make_shared<ParameterSE3Offset>();
  paramOffset->setId(0);
  graph.addParameter(paramOffset);

  auto e = std::make_shared<EdgeSE3Prior>();
  e->setVertex(0, v1);
  e->setInformation(EdgeSE3Prior::InformationType::Identity());
  e->setParameterId(0, paramOffset->id());
  graph.addEdge(e);

  JacobianWorkspace jacobianWorkspace;
  JacobianWorkspace numericJacobianWorkspace;
  numericJacobianWorkspace.updateSize(*e);
  numericJacobianWorkspace.allocate();

  // test in identity pose
  v1->setEstimate(Isometry3::Identity());
  e->setMeasurement(internal::randomIsometry3());
  evaluateJacobianUnary(*e, jacobianWorkspace, numericJacobianWorkspace);

  // test in random pose
  for (int k = 0; k < 100; ++k) {
    v1->setEstimate(internal::randomIsometry3());
    e->setMeasurement(internal::randomIsometry3());

    evaluateJacobianUnary(*e, jacobianWorkspace, numericJacobianWorkspace);
  }
}

TEST(Slam3D, EdgeSE3OffsetJacobian) {
  OptimizableGraph graph;

  auto v1 = std::make_shared<VertexSE3>();
  v1->setId(0);
  graph.addVertex(v1);

  auto v2 = std::make_shared<VertexSE3>();
  v2->setId(1);
  graph.addVertex(v2);

  auto paramOffset1 = std::make_shared<ParameterSE3Offset>();
  paramOffset1->setId(0);
  paramOffset1->setParam(internal::randomIsometry3());
  graph.addParameter(paramOffset1);
  auto paramOffset2 = std::make_shared<ParameterSE3Offset>();
  paramOffset2->setId(1);
  paramOffset2->setParam(internal::randomIsometry3());
  graph.addParameter(paramOffset2);

  auto e = std::make_shared<EdgeSE3Offset>();
  e->setVertex(0, v1);
  e->setVertex(1, v2);
  e->setInformation(EdgeSE3Offset::InformationType::Identity());
  e->setParameterId(0, paramOffset1->id());
  e->setParameterId(1, paramOffset2->id());
  graph.addEdge(e);

  JacobianWorkspace jacobianWorkspace;
  JacobianWorkspace numericJacobianWorkspace;
  numericJacobianWorkspace.updateSize(*e);
  numericJacobianWorkspace.allocate();

  // test in random pose
  for (int k = 0; k < 100; ++k) {
    v1->setEstimate(internal::randomIsometry3());
    v2->setEstimate(internal::randomIsometry3());
    e->setMeasurement(internal::randomIsometry3());

    evaluateJacobian(*e, jacobianWorkspace, numericJacobianWorkspace);
  }
}

// Error rotations in all branches of the quaternion extraction from a rotation
// matrix, i.e., around the identity and close to a half turn
TEST(Slam3D, EdgeSE3JacobianErrorRotations) {
  OptimizableGraph graph;

  auto v1 = std::make_shared<VertexSE3>();
  v1->setId(0);
  graph.addVertex(v1);
  auto v2 = std::make_shared<VertexSE3>();
  v2->setId(1);
  graph.addVertex(v2);

  auto paramOffset1 = std::make_shared<ParameterSE3Offset>();
  paramOffset1->setId(0);
  paramOffset1->setParam(internal::randomIsometry3());
  graph.addParameter(paramOffset1);
  auto paramOffset2 = std::make_shared<ParameterSE3Offset>();
  paramOffset2->setId(1);
  paramOffset2->setParam(internal::randomIsometry3());
  graph.addParameter(paramOffset2);

  auto e = std::make_shared<EdgeSE3>();
  e->setVertex(0, v1);
  e->setVertex(1, v2);
  graph.addEdge(e);
  auto eOffset = std::make_shared<EdgeSE3Offset>();
  eOffset->setVertex(0, v1);
  eOffset->setVertex(1, v2);
  eOffset->setParameterId(0, paramOffset1->id());
  eOffset->setParameterId(1, paramOffset2->id());
  graph.addEdge(eOffset);
  auto ePrior = std::make_shared<EdgeSE3Prior>();
  ePrior->setVertex(0, v1);
  ePrior->setParameterId(0, paramOffset1->id());
  graph.addEdge(ePrior);

  JacobianWorkspace jacobianWorkspace;
  JacobianWorkspace numericJacobianWorkspace;

  const std::vector<Vector3> axes = {
      {1., 0., 0.},  {0., 1., 0.},  {0., 0., 1.}, {-1., .1, .2},
      {.1, -1., .2}, {.1, .2, -1.}, {1., 1., 1.}, {-1., -1., -1.}};
  const std::vector<double> angles = {
      0., 1e-3, 2., 2.2, const_pi() - 1e-3, -2.2, -const_pi() + 1e-3};

  for (const Vector3& axis : axes) {
    for (const double angle : angles) {
      const Isometry3 error =
          Translation3(Vector3::Random()) * AngleAxis(angle, axis.normalized());
      v1->setEstimate(internal::randomIsometry3());
      v2->setEstimate(internal::randomIsometry3());

      e->setMeasurement(v1->estimate().inverse() * v2->estimate() *
                        error.inverse());
      evaluateJacobian(*e, jacobianWorkspace, numericJacobianWorkspace);

      eOffset->setMeasurement(
          (v1->estimate() * paramOffset1->param()).inverse() * v2->estimate() *
          paramOffset2->param() * error.inverse());
      evaluateJacobian(*eOffset, jacobianWorkspace, numericJacobianWorkspace);

      ePrior->setMeasurement(v1->estimate() * paramOffset1->param() *
                             error.inverse());
      evaluateJacobianUnary(*ePrior, jacobianWorkspace,
                            numericJacobianWorkspace);
    }
  }
}

TEST(Slam3D, EdgeSE3XYZPriorJacobian) {
  auto v1 = std::make_shared<VertexSE3>();
  v1->setId(0);

  EdgeSE3XYZPrior e;
  e.setVertex(0, v1);
  e.setInformation(EdgeSE3XYZPrior::InformationType::Identity());

  JacobianWorkspace jacobianWorkspace;
  JacobianWorkspace numericJacobianWorkspace;
  numericJacobianWorkspace.updateSize(e);
  numericJacobianWorkspace.allocate();

  // test in identity pose
  v1->setEstimate(Eigen::Isometry3d::Identity());
  e.setMeasurement(Eigen::Vector3d::Random());
  evaluateJacobianUnary(e, jacobianWorkspace, numericJacobianWorkspace);

  // test in random pose
  for (int k = 0; k < 10000; ++k) {
    v1->setEstimate(internal::randomIsometry3());
    e.setMeasurement(Eigen::Vector3d::Random());

    evaluateJacobianUnary(e, jacobianWorkspace, numericJacobianWorkspace);
  }
}

TEST(Slam3D, EdgeSE3PointXYZJacobian) {
  OptimizableGraph graph;

  auto v1 = std::make_shared<VertexSE3>();
  v1->setId(0);
  graph.addVertex(v1);

  auto v2 = std::make_shared<VertexPointXYZ>();
  v2->setId(1);
  graph.addVertex(v2);

  auto paramOffset = std::make_shared<ParameterSE3Offset>();
  paramOffset->setId(0);
  graph.addParameter(paramOffset);

  auto e = std::make_shared<EdgeSE3PointXYZ>();
  e->setVertex(0, v1);
  e->setVertex(1, v2);
  e->setInformation(EdgePointXYZ::InformationType::Identity());
  e->setParameterId(0, paramOffset->id());
  graph.addEdge(e);

  JacobianWorkspace jacobianWorkspace;
  JacobianWorkspace numericJacobianWorkspace;
  numericJacobianWorkspace.updateSize(*e);
  numericJacobianWorkspace.allocate();

  auto my_epsilon = [](const double, const double) { return 1e-3; };

  for (int k = 0; k < 10000; ++k) {
    paramOffset->setParam(internal::randomIsometry3());
    v1->setEstimate(internal::randomIsometry3());
    v2->setEstimate(Eigen::Vector3d::Random());
    e->setMeasurement(Eigen::Vector3d::Random());

    evaluateJacobian(*e, jacobianWorkspace, numericJacobianWorkspace,
                     my_epsilon);
  }
}

TEST(Slam3D, EdgePointXYZJacobian) {
  auto v1 = std::make_shared<VertexPointXYZ>();
  v1->setId(0);

  auto v2 = std::make_shared<VertexPointXYZ>();
  v2->setId(1);

  EdgePointXYZ e;
  e.setVertex(0, v1);
  e.setVertex(1, v2);
  e.setInformation(EdgePointXYZ::InformationType::Identity());

  JacobianWorkspace jacobianWorkspace;
  JacobianWorkspace numericJacobianWorkspace;
  numericJacobianWorkspace.updateSize(e);
  numericJacobianWorkspace.allocate();

  for (int k = 0; k < 10000; ++k) {
    v1->setEstimate(Eigen::Vector3d::Random());
    v2->setEstimate(Eigen::Vector3d::Random());
    e.setMeasurement(Eigen::Vector3d::Random());

    evaluateJacobian(e, jacobianWorkspace, numericJacobianWorkspace);
  }
}

/**
 * \brief Functor used to compute the Jacobian via AD
 */
struct RotationMatrix2QuaternionManifold {
  template <typename T>
  bool operator()(const T* rotMatSerialized, T* quaternion) const {
    typename Eigen::Matrix<T, 3, 3, Eigen::ColMajor>::ConstMapType R(
        rotMatSerialized);

    T t = R.trace();
    if (t > T(0)) {
      // cerr << "w";
      t = sqrt(t + T(1));
      // T w = T(0.5)*t;
      t = T(0.5) / t;
      quaternion[0] = (R(2, 1) - R(1, 2)) * t;
      quaternion[1] = (R(0, 2) - R(2, 0)) * t;
      quaternion[2] = (R(1, 0) - R(0, 1)) * t;
    } else {
      int i = 0;
      if (R(1, 1) > R(0, 0)) i = 1;
      if (R(2, 2) > R(i, i)) i = 2;
      int j = (i + 1) % 3;
      int k = (j + 1) % 3;
      // cerr << i;

      t = sqrt(R(i, i) - R(j, j) - R(k, k) + T(1.0));
      quaternion[i] = T(0.5) * t;
      t = T(0.5) / t;
      quaternion[j] = (R(j, i) + R(i, j)) * t;
      quaternion[k] = (R(k, i) + R(i, k)) * t;
      T w = (R(k, j) - R(j, k)) * t;
      // normalize to our manifold, such that w is positive
      if (w < cst(0)) {
        // cerr << "  normalizing w > 0  ";
        for (int l = 0; l < 3; ++l) quaternion[l] *= T(-1);
      }
    }
    return true;
  }
};

TEST(Slam3D, dqDRJacobian) {
  Eigen::Matrix<double, 3, 9, Eigen::RowMajor> dq_dR_AD;
  dq_dR_AD.setZero();  // avoid warning about uninitialized memory
  for (int k = 0; k < 10000; ++k) {
    // create a random rotation matrix by sampling a random 3d vector
    // that will be used in axis-angle representation to create the matrix
    Vector3 rotAxisAngle = Vector3::Random();
    rotAxisAngle += Vector3::Random();
    const AngleAxis rotation(rotAxisAngle.norm(), rotAxisAngle.normalized());
    Matrix3 Re = rotation.toRotationMatrix();

    // our analytic function which we want to evaluate
    Eigen::Matrix<double, 3, 9, Eigen::ColMajor> dq_dR;
    internal::compute_dq_dR(dq_dR, Re(0, 0), Re(1, 0), Re(2, 0), Re(0, 1),
                            Re(1, 1), Re(2, 1), Re(0, 2), Re(1, 2), Re(2, 2));

    // compute the Jacobian using AD
    double* parameters[] = {Re.data()};
    double* jacobians[] = {dq_dR_AD.data()};
    double value[3];
    const RotationMatrix2QuaternionManifold rot2quat;
    using RotationMatrix2QuaternionManifoldDims =
        ceres::internal::StaticParameterDims<9>;
    ceres::internal::AutoDifferentiate<3, RotationMatrix2QuaternionManifoldDims,
                                       RotationMatrix2QuaternionManifold,
                                       double>(rot2quat, parameters, 3, value,
                                               jacobians);

    const double maxDifference = (dq_dR - dq_dR_AD).array().abs().maxCoeff();
    EXPECT_NEAR(0., maxDifference, 1e-7);
  }
}

TEST(Slam3D, EdgeSE3PointXYZDepthJacobian) {
  OptimizableGraph graph;

  auto v1 = std::make_shared<VertexSE3>();
  v1->setId(0);
  graph.addVertex(v1);

  auto v2 = std::make_shared<VertexPointXYZ>();
  v2->setId(1);
  graph.addVertex(v2);

  auto paramOffset = std::make_shared<ParameterCamera>();
  paramOffset->setId(0);
  graph.addParameter(paramOffset);

  auto e = std::make_shared<EdgeSE3PointXYZDepth>();
  e->setVertex(0, v1);
  e->setVertex(1, v2);
  e->setInformation(EdgeSE3PointXYZDepth::InformationType::Identity());
  e->setParameterId(0, paramOffset->id());
  graph.addEdge(e);

  JacobianWorkspace jacobianWorkspace;
  JacobianWorkspace numericJacobianWorkspace;
  numericJacobianWorkspace.updateSize(*e);
  numericJacobianWorkspace.allocate();

  for (int k = 0; k < 10000; ++k) {
    g2o::CameraWithOffset cam_param(internal::randomIsometry3(), 1, 1, 0.5,
                                    0.5);
    paramOffset->setParam(cam_param);
    v1->setEstimate(internal::randomIsometry3());
    v2->setEstimate(randomPointWithDepth(v1->estimate() * cam_param.offset()));
    e->setMeasurement(Eigen::Vector3d::Random());

    evaluateJacobian(*e, jacobianWorkspace, numericJacobianWorkspace,
                     conservative_depth_epsilon);
  }
}

TEST(Slam3D, EdgeSE3PointXYZDisparityJacobian) {
  OptimizableGraph graph;

  auto v1 = std::make_shared<VertexSE3>();
  v1->setId(0);
  graph.addVertex(v1);

  auto v2 = std::make_shared<VertexPointXYZ>();
  v2->setId(1);
  graph.addVertex(v2);

  auto paramOffset = std::make_shared<ParameterCamera>();
  paramOffset->setId(0);
  graph.addParameter(paramOffset);

  auto e = std::make_shared<EdgeSE3PointXYZDisparity>();
  e->setVertex(0, v1);
  e->setVertex(1, v2);
  e->setInformation(EdgeSE3PointXYZDisparity::InformationType::Identity());
  e->setParameterId(0, paramOffset->id());
  graph.addEdge(e);

  JacobianWorkspace jacobianWorkspace;
  JacobianWorkspace numericJacobianWorkspace;
  numericJacobianWorkspace.updateSize(*e);
  numericJacobianWorkspace.allocate();

  for (int k = 0; k < 10000; ++k) {
    g2o::CameraWithOffset cam_param(internal::randomIsometry3(), 1, 1, 0.5,
                                    0.5);
    paramOffset->setParam(cam_param);
    v1->setEstimate(internal::randomIsometry3());
    v2->setEstimate(randomPointWithDepth(v1->estimate() * cam_param.offset()));
    e->setMeasurement(Eigen::Vector3d::Random());

    evaluateJacobian(*e, jacobianWorkspace, numericJacobianWorkspace,
                     conservative_depth_epsilon);
  }
}

TEST(Slam3D, EdgeSE3LotsOfXYZJacobian) {
  for (const int numPoints : {1, 2, 5}) {
    EdgeSE3LotsOfXYZ e;
    e.resize(numPoints + 1);

    auto pose = std::make_shared<VertexSE3>();
    pose->setId(0);
    e.setVertex(0, pose);
    std::vector<std::shared_ptr<VertexPointXYZ>> points;
    for (int i = 0; i < numPoints; ++i) {
      points.emplace_back(std::make_shared<VertexPointXYZ>());
      points.back()->setId(i + 1);
      e.setVertex(i + 1, points.back());
    }

    JacobianWorkspace jacobianWorkspace;
    // small values, otherwise the numeric Jacobian is not accurate enough
    for (int k = 0; k < 50; ++k) {
      Isometry3 randomPose = internal::randomIsometry3();
      randomPose.translation() *= 0.5;
      pose->setEstimate(randomPose);
      for (const auto& point : points)
        point->setEstimate(0.5 * Eigen::Vector3d::Random());
      e.setMeasurement(0.5 * VectorX::Random(3L * numPoints));

      evaluateJacobianVariable(e, jacobianWorkspace);
    }
  }
}
