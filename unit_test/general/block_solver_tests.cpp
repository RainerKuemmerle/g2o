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
#include <utility>
#include <vector>

#include "gmock/gmock.h"
#include "gtest/gtest.h"

#include "g2o/core/block_solver.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/optimization_algorithm_dogleg.h"
#include "g2o/core/optimization_algorithm_gauss_newton.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/core/sparse_block_matrix.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/solvers/eigen/linear_solver_eigen.h"
#include "g2o/types/slam2d/edge_se2.h"
#include "g2o/types/slam2d/edge_se2_pointxy.h"
#include "g2o/types/slam2d/vertex_point_xy.h"
#include "g2o/types/slam2d/vertex_se2.h"

namespace {

constexpr int kNumPoses = 4;
constexpr int kNumLandmarks = 3;

std::unique_ptr<g2o::BlockSolverX> createSolver() {
  return std::make_unique<g2o::BlockSolverX>(
      std::make_unique<
          g2o::LinearSolverEigen<g2o::BlockSolverX::PoseMatrixType>>());
}

/**
 * Poses observing all the landmarks, the first pose is fixed.
 */
class PosesAndLandmarks {
 public:
  explicit PosesAndLandmarks(bool marginalize) {
    for (int i = 0; i < kNumPoses; ++i) {
      auto pose = std::make_shared<g2o::VertexSE2>();
      pose->setId(i);
      pose->setFixed(i == 0);
      if (i > 0) pose->setEstimate(g2o::SE2((i * 1.1) + 0.3, 0.2 * i, 0.1 * i));
      optimizer.addVertex(pose);
      poses.push_back(pose);
      if (i == 0) continue;
      auto odometry = std::make_shared<g2o::EdgeSE2>();
      odometry->setVertex(0, poses[i - 1]);
      odometry->setVertex(1, poses[i]);
      odometry->setMeasurement(g2o::SE2(1, 0, 0));
      optimizer.addEdge(odometry);
    }
    for (int j = 0; j < kNumLandmarks; ++j) {
      auto landmark = std::make_shared<g2o::VertexPointXY>();
      landmark->setId(kNumPoses + j);
      landmark->setMarginalized(marginalize);
      landmark->setEstimate(g2o::Vector2(j + 0.3, 1.4));
      optimizer.addVertex(landmark);
      landmarks.push_back(landmark);
      for (int i = 0; i < kNumPoses; ++i) {
        auto observation = std::make_shared<g2o::EdgeSE2PointXY>();
        observation->setVertex(0, poses[i]);
        observation->setVertex(1, landmark);
        observation->setInformation(g2o::Matrix2::Identity() * 10);
        observation->setMeasurement(g2o::Vector2(j - i + (0.01 * i * j), 1.));
        optimizer.addEdge(observation);
      }
    }
  }

  template <typename Algorithm>
  void initialize() {
    optimizer.setAlgorithm(std::make_shared<Algorithm>(createSolver()));
    optimizer.initializeOptimization();
  }

  g2o::MatrixX covarianceOfLastPose() {
    g2o::SparseBlockMatrixX covariance;
    const auto& pose = poses.back();
    if (!optimizer.computeMarginals(covariance, pose.get()))
      return g2o::MatrixX();
    return *covariance.block(pose->hessianIndex(), pose->hessianIndex());
  }

  g2o::SparseOptimizer optimizer;
  std::vector<std::shared_ptr<g2o::VertexSE2>> poses;
  std::vector<std::shared_ptr<g2o::VertexPointXY>> landmarks;
};

}  // namespace

// The system does not depend on the damping nor on using the Schur complement
TEST(BlockSolver, MarginalsWithSchurComplementAreNotDamped) {
  PosesAndLandmarks reference(false);
  reference.initialize<g2o::OptimizationAlgorithmLevenberg>();
  PosesAndLandmarks schur(true);
  schur.initialize<g2o::OptimizationAlgorithmLevenberg>();

  // A single iteration has the largest damping factor
  ASSERT_EQ(1, reference.optimizer.optimize(1));
  ASSERT_EQ(1, schur.optimizer.optimize(1));

  const g2o::MatrixX expected = reference.covarianceOfLastPose();
  const g2o::MatrixX actual = schur.covarianceOfLastPose();
  ASSERT_EQ(3, expected.rows());
  ASSERT_EQ(3, actual.rows());
  EXPECT_TRUE(actual.isApprox(expected, 1e-9)) << "expected\n"
                                               << expected << "\nactual\n"
                                               << actual;
}

TEST(BlockSolver, MarginalsOfUnavailableVertexFail) {
  PosesAndLandmarks data(true);
  data.initialize<g2o::OptimizationAlgorithmGaussNewton>();
  ASSERT_EQ(3, data.optimizer.optimize(3));

  g2o::SparseBlockMatrixX covariance;
  // marginalized
  EXPECT_FALSE(
      data.optimizer.computeMarginals(covariance, data.landmarks[0].get()));
  // fixed
  EXPECT_FALSE(data.optimizer.computeMarginals(
      covariance, g2o::SparseOptimizer::VertexContainer{data.poses[0]}));
}

TEST(BlockSolver, MultiplyHessianWithSchurComplement) {
  std::vector<g2o::VectorX> results;
  for (const bool marginalize : {false, true}) {
    PosesAndLandmarks data(marginalize);
    auto solver = createSolver();
    data.optimizer.initializeOptimization();
    data.optimizer.computeActiveErrors();
    solver->setSchur(marginalize);
    ASSERT_TRUE(solver->init(&data.optimizer));
    ASSERT_TRUE(solver->buildStructure());
    solver->buildSystem();
    const int size = static_cast<int>(solver->vectorSize());
    ASSERT_EQ((3 * (kNumPoses - 1)) + (2 * kNumLandmarks), size);
    const g2o::VectorX x = g2o::VectorX::LinSpaced(size, -1., 2.);
    results.emplace_back(g2o::VectorX::Zero(size));
    solver->multiplyHessian(results.back().data(), x.data());
  }
  EXPECT_TRUE(results[0].isApprox(results[1], 1e-12));
}

TEST(BlockSolver, DoglegWithSchurComplement) {
  std::vector<int> iterations;
  std::vector<double> chi2;
  for (const bool marginalize : {false, true}) {
    PosesAndLandmarks data(marginalize);
    data.initialize<g2o::OptimizationAlgorithmDogleg>();
    iterations.push_back(data.optimizer.optimize(5));
    data.optimizer.computeActiveErrors();
    chi2.push_back(data.optimizer.activeChi2());
  }
  EXPECT_EQ(iterations[0], iterations[1]);
  EXPECT_NEAR(chi2[0], chi2[1], 1e-9);
}

TEST(GaussNewton, FailureKeepsEstimate) {
  g2o::SparseOptimizer optimizer;
  optimizer.setAlgorithm(
      std::make_shared<g2o::OptimizationAlgorithmGaussNewton>(createSolver()));
  auto v0 = std::make_shared<g2o::VertexSE2>();
  v0->setId(0);
  v0->setFixed(true);
  auto v1 = std::make_shared<g2o::VertexSE2>();
  v1->setId(1);
  optimizer.addVertex(v0);
  optimizer.addVertex(v1);
  auto e = std::make_shared<g2o::EdgeSE2>();
  e->setVertex(0, v0);
  e->setVertex(1, v1);
  e->setMeasurement(g2o::SE2(1, 0, 0));
  optimizer.addEdge(e);
  optimizer.initializeOptimization();
  ASSERT_EQ(1, optimizer.optimize(1));

  const g2o::Vector3 before(1.2, 0.1, 0.1);
  v1->setEstimate(g2o::SE2(before));
  e->information()(0, 0) = -1;  // not positive definite
  EXPECT_EQ(0, optimizer.optimize(1));
  EXPECT_TRUE(v1->estimate().toVector().isApprox(before));
}

TEST(BlockSolver, HessianOfUnmappedVertex) {
  auto vertex = std::make_shared<g2o::VertexSE2>();
  EXPECT_EQ(0, vertex->hessianMap().size());
  EXPECT_FALSE(vertex->solveDirect());
  EXPECT_TRUE(vertex->b().isZero());
}

// vertices must not refer to memory which is not owned by a solver anymore
TEST(BlockSolver, VerticesAreUnmapped) {
  auto data = std::make_unique<PosesAndLandmarks>(true);
  const auto pose = data->poses[1];
  const auto landmark = data->landmarks[0];
  data->initialize<g2o::OptimizationAlgorithmGaussNewton>();
  ASSERT_EQ(1, data->optimizer.optimize(1));
  EXPECT_EQ(3, pose->hessianMap().rows());
  EXPECT_EQ(2, landmark->hessianMap().rows());

  // the structure is rebuilt without the vertex
  pose->setFixed(true);
  data->optimizer.initializeOptimization();
  ASSERT_EQ(1, data->optimizer.optimize(1));
  EXPECT_EQ(nullptr, pose->hessianData());
  EXPECT_EQ(2, landmark->hessianMap().rows());

  // the solver is destroyed
  data->optimizer.setAlgorithm(nullptr);
  EXPECT_EQ(nullptr, landmark->hessianData());

  // the optimizer is destroyed
  data->initialize<g2o::OptimizationAlgorithmGaussNewton>();
  ASSERT_EQ(1, data->optimizer.optimize(1));
  EXPECT_NE(nullptr, landmark->hessianData());
  data.reset();
  EXPECT_EQ(nullptr, landmark->hessianData());
}

// moved vertices must not refer to the solver of the other graph
TEST(BlockSolver, AddGraphUnmapsVertices) {
  PosesAndLandmarks data(true);
  data.initialize<g2o::OptimizationAlgorithmGaussNewton>();
  ASSERT_EQ(1, data.optimizer.optimize(1));
  ASSERT_NE(nullptr, data.poses[1]->hessianData());
  ASSERT_NE(nullptr, data.landmarks[0]->hessianData());

  g2o::SparseOptimizer graph;
  ASSERT_TRUE(graph.addGraph(data.optimizer));
  EXPECT_EQ(nullptr, data.poses[1]->hessianData());
  EXPECT_EQ(nullptr, data.landmarks[0]->hessianData());
}

TEST(BlockSolver, VertexDestroyedBeforeSolver) {
  auto solver = createSolver();
  auto data = std::make_unique<PosesAndLandmarks>(true);
  data->optimizer.initializeOptimization();
  ASSERT_TRUE(solver->init(&data->optimizer));
  ASSERT_TRUE(solver->buildStructure());
  data.reset();
  solver.reset();
}
