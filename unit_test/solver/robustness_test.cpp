// g2o - General Graph Optimization
// Copyright (C) 2026 R. Kuemmerle, G. Grisetti, W. Burgard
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
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "g2o/config.h"
#include "g2o/core/block_solver.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/linear_solver.h"
#include "g2o/core/optimization_algorithm_dogleg.h"
#include "g2o/core/optimization_algorithm_gauss_newton.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/core/sparse_block_matrix.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/solvers/dense/linear_solver_dense.h"
#include "g2o/solvers/eigen/linear_solver_block_cholesky.h"
#include "g2o/solvers/eigen/linear_solver_eigen.h"
#include "g2o/solvers/pcg/linear_solver_pcg.h"
#ifdef G2O_HAVE_CSPARSE
#include "g2o/solvers/csparse/linear_solver_csparse.h"
#endif
#ifdef G2O_HAVE_CHOLMOD
#include "g2o/solvers/cholmod/linear_solver_cholmod.h"
#endif
#include "g2o/types/slam2d/edge_se2.h"
#include "g2o/types/slam2d/edge_se2_pointxy.h"
#include "g2o/types/slam2d/se2.h"
#include "g2o/types/slam2d/vertex_point_xy.h"
#include "g2o/types/slam2d/vertex_se2.h"

namespace {

using BlockSolver = g2o::BlockSolver_3_2;
using PoseMatrix = BlockSolver::PoseMatrixType;

template <template <typename> class LinearSolver>
struct Solvers {
  static std::unique_ptr<g2o::LinearSolver<PoseMatrix>> linear() {
    return std::make_unique<LinearSolver<PoseMatrix>>();
  }
};

using LinearSolvers = ::testing::Types<
#ifdef G2O_HAVE_CSPARSE
    Solvers<g2o::LinearSolverCSparse>,
#endif
#ifdef G2O_HAVE_CHOLMOD
    Solvers<g2o::LinearSolverCholmod>,
#endif
    Solvers<g2o::LinearSolverEigen>, Solvers<g2o::LinearSolverBlockCholesky>,
    Solvers<g2o::LinearSolverDense>, Solvers<g2o::LinearSolverPCG>>;

//! error becomes NaN if the second vertex moves further than 0.5 in x
class EdgeNanFarAway : public g2o::EdgeSE2 {
 public:
  bool evaluate(bool withJacobians) override {
    const bool result = g2o::EdgeSE2::evaluate(withJacobians);
    if (vertexXnRaw<1>()->estimate().translation().x() > 0.5)
      error_[0] = std::numeric_limits<double>::quiet_NaN();
    return result;
  }
};

std::shared_ptr<g2o::VertexSE2> addPose(g2o::SparseOptimizer& optimizer, int id,
                                        const g2o::SE2& estimate, bool fixed) {
  auto v = std::make_shared<g2o::VertexSE2>();
  v->setId(id);
  v->setEstimate(estimate);
  v->setFixed(fixed);
  optimizer.addVertex(v);
  return v;
}

template <typename Edge = g2o::EdgeSE2>
std::shared_ptr<Edge> addOdometry(g2o::SparseOptimizer& optimizer, int from,
                                  int to, double information = 1.) {
  auto e = std::make_shared<Edge>();
  e->setVertex(0, optimizer.vertex(from));
  e->setVertex(1, optimizer.vertex(to));
  e->setMeasurement(g2o::SE2(1, 0, 0));
  e->setInformation(information * g2o::Matrix3::Identity());
  optimizer.addEdge(e);
  return e;
}

template <typename T>
class Robustness : public ::testing::Test {
 protected:
  template <typename Algorithm>
  static std::shared_ptr<g2o::OptimizationAlgorithm> algorithm() {
    return std::make_shared<Algorithm>(
        std::make_unique<BlockSolver>(T::linear()));
  }

  static std::vector<std::shared_ptr<g2o::OptimizationAlgorithm>> algorithms() {
    return {algorithm<g2o::OptimizationAlgorithmGaussNewton>(),
            algorithm<g2o::OptimizationAlgorithmLevenberg>(),
            algorithm<g2o::OptimizationAlgorithmDogleg>()};
  }
};
TYPED_TEST_SUITE(Robustness, LinearSolvers, );

TYPED_TEST(Robustness, AllPosesFixed) {
  for (const auto& algorithm : TestFixture::algorithms()) {
    g2o::SparseOptimizer optimizer;
    optimizer.setAlgorithm(algorithm);
    for (int i = 0; i < 3; ++i) addPose(optimizer, i, g2o::SE2(i, 0, 0), true);
    std::vector<std::shared_ptr<g2o::VertexPointXY>> landmarks;
    for (int j = 0; j < 2; ++j) {
      auto p = std::make_shared<g2o::VertexPointXY>();
      p->setId(10 + j);
      p->setMarginalized(true);
      optimizer.addVertex(p);
      landmarks.push_back(p);
      for (int i = 0; i < 3; ++i) {
        auto e = std::make_shared<g2o::EdgeSE2PointXY>();
        e->setVertex(0, optimizer.vertex(i));
        e->setVertex(1, p);
        e->setMeasurement(g2o::Vector2(1 + j - i, 2));
        optimizer.addEdge(e);
      }
    }
    ASSERT_TRUE(optimizer.initializeOptimization());
    EXPECT_GT(optimizer.optimize(10), 0);
    for (int j = 0; j < 2; ++j)
      EXPECT_TRUE(
          landmarks[j]->estimate().isApprox(g2o::Vector2(1 + j, 2), 1e-6))
          << landmarks[j]->estimate().transpose();

    // there is no covariance of a landmark
    g2o::SparseBlockMatrixX covariance;
    EXPECT_TRUE(optimizer.computeMarginals(
        covariance, g2o::SparseOptimizer::VertexContainer{}));
    EXPECT_FALSE(optimizer.computeMarginals(covariance, landmarks[0].get()));
  }
}

TYPED_TEST(Robustness, NanIsAFailure) {
  // with and without the Schur complement
  for (const bool schur : {false, true}) {
    for (const auto& algorithm : TestFixture::algorithms()) {
      g2o::SparseOptimizer optimizer;
      optimizer.setAlgorithm(algorithm);
      addPose(optimizer, 0, g2o::SE2(), true);
      auto v = addPose(optimizer, 1, g2o::SE2(1.1, .1, .1), false);
      addOdometry(optimizer, 0, 1, schur ? 1. : std::nan(""));
      auto p = std::make_shared<g2o::VertexPointXY>();
      if (schur) {
        p->setId(2);
        p->setMarginalized(true);
        optimizer.addVertex(p);
        auto observation = std::make_shared<g2o::EdgeSE2PointXY>();
        observation->setVertex(0, v);
        observation->setVertex(1, p);
        observation->setMeasurement(g2o::Vector2(1, 1));
        observation->setInformation(std::nan("") * g2o::Matrix2::Identity());
        optimizer.addEdge(observation);
      }

      ASSERT_TRUE(optimizer.initializeOptimization());
      EXPECT_EQ(0, optimizer.optimize(5));
      EXPECT_EQ(g2o::Vector3(1.1, .1, .1), v->estimate().toVector());
      EXPECT_EQ(g2o::Vector2::Zero(), p->estimate());
    }
  }
}

// a failing solver leads to a NaN step, which is not applied
TYPED_TEST(Robustness, SingularLandmarkKeepsEstimate) {
  g2o::SparseOptimizer optimizer;
  optimizer.setAlgorithm(
      TestFixture::template algorithm<g2o::OptimizationAlgorithmGaussNewton>());
  addPose(optimizer, 0, g2o::SE2(), true);
  auto p = std::make_shared<g2o::VertexPointXY>();
  p->setId(1);
  p->setMarginalized(true);
  optimizer.addVertex(p);
  auto e = std::make_shared<g2o::EdgeSE2PointXY>();
  e->setVertex(0, optimizer.vertex(0));
  e->setVertex(1, p);
  e->setMeasurement(g2o::Vector2(1, 1));
  e->setInformation(g2o::Matrix2::Zero());
  optimizer.addEdge(e);
  ASSERT_TRUE(optimizer.initializeOptimization());
  EXPECT_EQ(0, optimizer.optimize(1));
  EXPECT_EQ(g2o::Vector2::Zero(), p->estimate());
}

// Levenberg and Dogleg reduce the step if the error turns NaN
TYPED_TEST(Robustness, StepIntoNanIsShortened) {
  for (const auto& algorithm :
       {TestFixture::template algorithm<g2o::OptimizationAlgorithmLevenberg>(),
        TestFixture::template algorithm<g2o::OptimizationAlgorithmDogleg>()}) {
    g2o::SparseOptimizer optimizer;
    optimizer.setAlgorithm(algorithm);
    addPose(optimizer, 0, g2o::SE2(), true);
    auto v = addPose(optimizer, 1, g2o::SE2(), false);
    addOdometry<EdgeNanFarAway>(optimizer, 0, 1);
    ASSERT_TRUE(optimizer.initializeOptimization());
    EXPECT_EQ(1, optimizer.optimize(1));
    EXPECT_GT(v->estimate().translation().x(), 0.);
    EXPECT_LE(v->estimate().translation().x(), 0.5);
  }
}

TYPED_TEST(Robustness, LinearSolverReportsFailure) {
  const int blockIndices[] = {3, 6};
  g2o::SparseBlockMatrix<PoseMatrix> A(blockIndices, blockIndices, 2, 2);
  *A.block(0, 0, true) = 2. * PoseMatrix::Identity();
  *A.block(1, 1, true) = 2. * PoseMatrix::Identity();
  *A.block(0, 1, true) = PoseMatrix::Identity();
  g2o::VectorX x = g2o::VectorX::Zero(6);
  g2o::VectorX b = g2o::VectorX::LinSpaced(6, 1., 6.);
  const auto solve = [&] {
    auto solver = TypeParam::linear();
    solver->init();
    return solver->solve(A, x.data(), b.data());
  };

  EXPECT_TRUE(solve());
  b.setZero();
  EXPECT_TRUE(solve());
  EXPECT_TRUE(x.isZero());

  b.setLinSpaced(1., 6.);
  *A.block(0, 1) = 3. * PoseMatrix::Identity();  // indefinite
  EXPECT_FALSE(solve());

  *A.block(0, 1) = std::nan("") * PoseMatrix::Identity();
  EXPECT_FALSE(solve());

  *A.block(0, 1) = PoseMatrix::Identity();
  b(4) = std::nan("");
  EXPECT_FALSE(solve());
}

// there is no step left to take, Dogleg has to stop after a single attempt
TYPED_TEST(Robustness, DoglegStopsAtTheOptimum) {
  auto dogleg = std::make_shared<g2o::OptimizationAlgorithmDogleg>(
      std::make_unique<BlockSolver>(TypeParam::linear()));
  g2o::SparseOptimizer optimizer;
  optimizer.setAlgorithm(dogleg);
  addPose(optimizer, 0, g2o::SE2(), true);
  auto v = addPose(optimizer, 1, g2o::SE2(1, 0, 0), false);
  addOdometry(optimizer, 0, 1);
  ASSERT_TRUE(optimizer.initializeOptimization());
  const double trustRegion = dogleg->trustRegion();
  EXPECT_EQ(1, optimizer.optimize(10));
  EXPECT_EQ(g2o::Vector3(1, 0, 0), v->estimate().toVector());
  EXPECT_EQ(trustRegion, dogleg->trustRegion());
}

// b^T H b is zero or negative, there is no minimum in the direction of b
TYPED_TEST(Robustness, DoglegIndefiniteHessian) {
  // the small trust region enforces using the steepest descent step
  for (const char* parameters : {"initialDelta=1e4", "initialDelta=0.1"}) {
    for (const double x : {2., 1.}) {
      const auto dogleg =
          TestFixture::template algorithm<g2o::OptimizationAlgorithmDogleg>();
      ASSERT_TRUE(dogleg->updatePropertiesFromString(parameters));
      g2o::SparseOptimizer optimizer;
      optimizer.setAlgorithm(dogleg);
      addPose(optimizer, 0, g2o::SE2(), true);
      auto v = addPose(optimizer, 1, g2o::SE2(x, 1, 0), false);
      auto e = addOdometry(optimizer, 0, 1);
      e->setInformation(g2o::Vector3(1, -1, 1).asDiagonal());
      ASSERT_TRUE(optimizer.initializeOptimization());
      optimizer.optimize(3);
      EXPECT_TRUE(v->estimate().toVector().allFinite())
          << v->estimate().toVector().transpose();
    }
  }
}

// Dense and PCG do not support marginals at all
TYPED_TEST(Robustness, NotFiniteMarginalsAreAFailure) {
  // with and without the Schur complement
  for (const bool schur : {false, true}) {
    // 1e-320 passes the decomposition, but its inverse overflows
    for (const double information :
         {std::nan(""), std::numeric_limits<double>::infinity(), 1e-320}) {
      g2o::SparseOptimizer optimizer;
      optimizer.setAlgorithm(TestFixture::template algorithm<
                             g2o::OptimizationAlgorithmGaussNewton>());
      addPose(optimizer, 0, g2o::SE2(), true);
      auto v = addPose(optimizer, 1, g2o::SE2(1.1, .1, .1), false);
      auto odometry = addOdometry(optimizer, 0, 1);
      if (schur) {
        auto p = std::make_shared<g2o::VertexPointXY>();
        p->setId(2);
        p->setMarginalized(true);
        optimizer.addVertex(p);
        auto observation = std::make_shared<g2o::EdgeSE2PointXY>();
        observation->setVertex(0, v);
        observation->setVertex(1, p);
        observation->setMeasurement(g2o::Vector2(1, 1));
        observation->setInformation(g2o::Vector2(1, information).asDiagonal());
        optimizer.addEdge(observation);
      } else {
        odometry->setInformation(g2o::Vector3(1, information, 1).asDiagonal());
      }
      ASSERT_TRUE(optimizer.initializeOptimization());
      optimizer.optimize(1);
      // a tiny information of the landmark does not affect the pose
      if (schur && information == 1e-320) continue;
      g2o::SparseBlockMatrixX covariance;
      EXPECT_FALSE(optimizer.computeMarginals(covariance, v.get()))
          << "schur " << schur << " information " << information;
    }
  }
}

TEST(LinearSolverPCG, IterationLimitIsNoFailure) {
  const int blockIndices[] = {3, 6};
  g2o::SparseBlockMatrix<PoseMatrix> A(blockIndices, blockIndices, 2, 2);
  *A.block(0, 0, true) = 2. * PoseMatrix::Identity();
  *A.block(1, 1, true) = 3. * PoseMatrix::Identity();
  *A.block(0, 1, true) = PoseMatrix::Ones() * .1;
  g2o::VectorX x = g2o::VectorX::Zero(6);
  g2o::VectorX b = g2o::VectorX::LinSpaced(6, 1., 6.);
  g2o::LinearSolverPCG<PoseMatrix> solver;
  solver.setMaxIterations(1);
  solver.setTolerance(0.);
  solver.init();
  EXPECT_TRUE(solver.solve(A, x.data(), b.data()));
}

}  // namespace
