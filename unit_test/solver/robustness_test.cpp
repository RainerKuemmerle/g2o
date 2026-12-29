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

std::shared_ptr<g2o::VertexSE2> addPose(g2o::SparseOptimizer& optimizer, int id,
                                        const g2o::SE2& estimate, bool fixed) {
  auto v = std::make_shared<g2o::VertexSE2>();
  v->setId(id);
  v->setEstimate(estimate);
  v->setFixed(fixed);
  optimizer.addVertex(v);
  return v;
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

}  // namespace
