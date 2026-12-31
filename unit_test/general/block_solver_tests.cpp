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

#include <cstddef>
#include <memory>
#include <utility>
#include <vector>

#include "gmock/gmock.h"
#include "gtest/gtest.h"

#include "g2o/core/base_fixed_sized_edge.h"
#include "g2o/core/batch_stats.h"
#include "g2o/core/block_solver.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/hyper_graph.h"
#include "g2o/core/optimizable_graph.h"
#include "g2o/core/optimization_algorithm_dogleg.h"
#include "g2o/core/optimization_algorithm_gauss_newton.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/core/sparse_block_matrix.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/solvers/eigen/linear_solver_eigen.h"
#include "g2o/types/slam2d/edge_pointxy.h"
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

/**
 * The landmark as observed by the middle of two poses. The measurement is a
 * scalar, as MSVC fails to link if BaseEdge<2, Vector2>, which is exported by
 * the types of slam2d, is also instantiated by another file of the test.
 */
class EdgeTwoPosesPoint
    : public g2o::BaseFixedSizedEdge<2, double, g2o::VertexSE2, g2o::VertexSE2,
                                     g2o::VertexPointXY> {
 public:
  bool evaluate(bool /*withJacobians*/) override {
    const g2o::Vector2 center =
        0.5 * (vertexXnRaw<0>()->estimate().translation() +
               vertexXnRaw<1>()->estimate().translation());
    error_ =
        vertexXnRaw<2>()->estimate() - center - g2o::Vector2(0.2, measurement_);
    return false;
  }
};

//! gives access to the pattern of the reduced system
class InspectableBlockSolver : public g2o::BlockSolverX {
 public:
  using g2o::BlockSolverX::BlockSolverX;
  [[nodiscard]] std::size_t reducedBlocks() const {
    return Hschur_->nonZeroBlocks();
  }
};

/**
 * A chain of poses observing landmarks, each pose sees only a few of them. The
 * first pose is fixed. Optionally edges on level 1 connect poses and landmarks
 * which are not connected otherwise.
 */
struct ChainWithOutliers {
  static constexpr int kPoses = 8;
  static constexpr int kPoints = 7;

  explicit ChainWithOutliers(bool withOutliers) {
    for (int i = 0; i < kPoses; ++i) {
      auto pose = std::make_shared<g2o::VertexSE2>();
      pose->setId(i);
      pose->setFixed(i == 0);
      pose->setEstimate(g2o::SE2(i + (0.1 * (i % 3)), 0.05 * i, 0.02 * i));
      optimizer.addVertex(pose);
      poses.push_back(pose);
      if (i == 0) continue;
      auto odometry = std::make_shared<g2o::EdgeSE2>();
      odometry->setVertex(0, poses[i - 1]);
      odometry->setVertex(1, pose);
      odometry->setMeasurement(g2o::SE2(1, 0, 0));
      optimizer.addEdge(odometry);
    }
    for (int j = 0; j < kPoints; ++j) {
      auto point = std::make_shared<g2o::VertexPointXY>();
      point->setId(kPoses + j);
      point->setMarginalized(true);
      point->setEstimate(g2o::Vector2(j + 0.4, 1.2));
      optimizer.addVertex(point);
      points.push_back(point);
    }
    // point j is observed by pose j and j + 1
    for (int j = 0; j < kPoints; ++j) {
      observe(j, j, 0);
      observe(j + 1, j, 0);
    }
    // a point only observed by the fixed pose
    auto point = std::make_shared<g2o::VertexPointXY>();
    point->setId(kPoses + kPoints);
    point->setMarginalized(true);
    optimizer.addVertex(point);
    points.push_back(point);
    observe(0, kPoints, 0);
    // edges with three vertices, the second one has a fixed vertex
    observeFromTwo(2, 5, 3, 0);
    observeFromTwo(0, 6, 5, 0);

    if (!withOutliers) return;
    for (int i = 0; i < kPoses; ++i) {
      observe(i, (i + 3) % kPoints, 1);
      observe(i, kPoints, 1);
    }
    observeFromTwo(1, 7, 0, 1);
  }

  void observe(int pose, int point, int level) {
    auto e = std::make_shared<g2o::EdgeSE2PointXY>();
    e->setVertex(0, poses[pose]);
    e->setVertex(1, points[point]);
    e->setMeasurement(g2o::Vector2(point - pose + 0.3, 1.));
    e->setLevel(level);
    optimizer.addEdge(e);
  }

  void observeFromTwo(int pose1, int pose2, int point, int level) {
    auto e = std::make_shared<EdgeTwoPosesPoint>();
    e->setVertex(0, poses[pose1]);
    e->setVertex(1, poses[pose2]);
    e->setVertex(2, points[point]);
    e->setMeasurement(1.1);
    e->setInformation(g2o::Matrix2::Identity());
    e->setLevel(level);
    optimizer.addEdge(e);
  }

  g2o::SparseOptimizer optimizer;
  std::vector<std::shared_ptr<g2o::VertexSE2>> poses;
  std::vector<std::shared_ptr<g2o::VertexPointXY>> points;
};

//! connect the landmarks of the graph with each other
void connectLandmarks(PosesAndLandmarks& data) {
  for (int j = 1; j < kNumLandmarks; ++j) {
    auto e = std::make_shared<g2o::EdgePointXY>();
    e->setVertex(0, data.landmarks[j - 1]);
    e->setVertex(1, data.landmarks[j]);
    e->setMeasurement(g2o::Vector2(1., 0.));
    data.optimizer.addEdge(e);
  }
}

std::vector<g2o::Vector2> estimates(const PosesAndLandmarks& data) {
  std::vector<g2o::Vector2> result;
  result.reserve(data.poses.size() + data.landmarks.size());
  for (const auto& v : data.poses)
    result.emplace_back(v->estimate().translation());
  for (const auto& v : data.landmarks) result.emplace_back(v->estimate());
  return result;
}

template <typename Algorithm>
class BlockSolverMarginalization : public ::testing::Test {};

using Algorithms = ::testing::Types<g2o::OptimizationAlgorithmGaussNewton,
                                    g2o::OptimizationAlgorithmLevenberg,
                                    g2o::OptimizationAlgorithmDogleg>;
}  // namespace

TYPED_TEST_SUITE(BlockSolverMarginalization, Algorithms, );

// the Schur complement cannot solve for connected marginalized vertices
TYPED_TEST(BlockSolverMarginalization, ConnectedVerticesAreRejected) {
  PosesAndLandmarks data(true);
  data.template initialize<TypeParam>();
  ASSERT_EQ(1, data.optimizer.optimize(1));

  // a former structure must not be used anymore
  connectLandmarks(data);
  ASSERT_TRUE(data.optimizer.initializeOptimization());
  const std::vector<g2o::Vector2> before = estimates(data);
  EXPECT_EQ(0, data.optimizer.optimize(2));
  EXPECT_EQ(0, data.optimizer.optimize(2));
  EXPECT_EQ(before, estimates(data));
  g2o::SparseBlockMatrixX covariance;
  EXPECT_FALSE(
      data.optimizer.computeMarginals(covariance, data.poses.back().get()));
  EXPECT_EQ(nullptr, data.landmarks[0]->hessianData());

  // online processing requires the structure
  g2o::HyperGraph::VertexSet vset;
  g2o::HyperGraph::EdgeSet eset;
  EXPECT_FALSE(data.optimizer.updateInitialization(vset, eset));
  EXPECT_EQ(-1, data.optimizer.optimize(1, true));
  EXPECT_EQ(before, estimates(data));

  // the landmarks 0 and 2 are not connected with each other
  data.landmarks[1]->setMarginalized(false);
  ASSERT_TRUE(data.optimizer.initializeOptimization());
  ASSERT_EQ(1, data.optimizer.optimize(1));

  // same optimum as without marginalization
  PosesAndLandmarks reference(false);
  connectLandmarks(reference);
  reference.template initialize<TypeParam>();
  reference.optimizer.optimize(10);
  data.optimizer.optimize(10);
  reference.optimizer.computeActiveErrors();
  data.optimizer.computeActiveErrors();
  EXPECT_NEAR(reference.optimizer.activeChi2(), data.optimizer.activeChi2(),
              1e-6);
}

// online processing cannot extend the part of the system which is marginalized
TYPED_TEST(BlockSolverMarginalization, OnlineEdgesOfLandmarksAreRejected) {
  for (const bool betweenLandmarks : {true, false}) {
    PosesAndLandmarks data(true);
    data.template initialize<TypeParam>();
    ASSERT_EQ(1, data.optimizer.optimize(1));

    std::shared_ptr<g2o::OptimizableGraph::Edge> edge;
    if (betweenLandmarks) {
      auto e = std::make_shared<g2o::EdgePointXY>();
      e->setVertex(0, data.landmarks[0]);
      e->setMeasurement(g2o::Vector2(1., 0.));
      edge = e;
    } else {
      auto e = std::make_shared<g2o::EdgeSE2PointXY>();
      e->setVertex(0, data.poses[1]);
      e->setMeasurement(g2o::Vector2(0., 1.));
      edge = e;
    }
    edge->setVertex(1, data.landmarks[1]);
    ASSERT_TRUE(data.optimizer.addEdge(edge));

    const std::vector<g2o::Vector2> before = estimates(data);
    g2o::HyperGraph::VertexSet vset;
    g2o::HyperGraph::EdgeSet eset{edge};
    EXPECT_FALSE(data.optimizer.updateInitialization(vset, eset));
    // the structure lacks the edge, do not solve without it
    EXPECT_EQ(-1, data.optimizer.optimize(1, true));
    EXPECT_EQ(before, estimates(data));

    // batch processing supports the observation of a landmark
    ASSERT_TRUE(data.optimizer.initializeOptimization());
    EXPECT_EQ(betweenLandmarks ? 0 : 1, data.optimizer.optimize(1));
  }
}

TYPED_TEST(BlockSolverMarginalization, OnlinePosesAreRejected) {
  PosesAndLandmarks data(true);
  data.template initialize<TypeParam>();
  ASSERT_EQ(1, data.optimizer.optimize(1));

  auto pose = std::make_shared<g2o::VertexSE2>();
  pose->setId(kNumPoses + kNumLandmarks);
  pose->setEstimate(g2o::SE2(kNumPoses, 0., 0.));
  ASSERT_TRUE(data.optimizer.addVertex(pose));
  auto odometry = std::make_shared<g2o::EdgeSE2>();
  odometry->setVertex(0, data.poses.back());
  odometry->setVertex(1, pose);
  odometry->setMeasurement(g2o::SE2(1, 0, 0));
  ASSERT_TRUE(data.optimizer.addEdge(odometry));

  g2o::HyperGraph::VertexSet vset{pose};
  g2o::HyperGraph::EdgeSet eset{odometry};
  EXPECT_FALSE(data.optimizer.updateInitialization(vset, eset));
  EXPECT_EQ(-1, data.optimizer.optimize(1, true));
  ASSERT_TRUE(data.optimizer.initializeOptimization());
  EXPECT_EQ(1, data.optimizer.optimize(1));
}

// with and without a Schur complement for the former vertices
TYPED_TEST(BlockSolverMarginalization, OnlineLandmarksAreRejected) {
  for (const bool marginalize : {true, false}) {
    PosesAndLandmarks data(marginalize);
    data.template initialize<TypeParam>();
    ASSERT_EQ(1, data.optimizer.optimize(1));

    auto landmark = std::make_shared<g2o::VertexPointXY>();
    landmark->setId(kNumPoses + kNumLandmarks);
    landmark->setMarginalized(true);
    landmark->setEstimate(g2o::Vector2(1.5, 2.));
    ASSERT_TRUE(data.optimizer.addVertex(landmark));
    g2o::HyperGraph::EdgeSet eset;
    for (const auto& pose : data.poses) {
      auto e = std::make_shared<g2o::EdgeSE2PointXY>();
      e->setVertex(0, pose);
      e->setVertex(1, landmark);
      e->setMeasurement(g2o::Vector2(1.5 - pose->id(), 2.));
      ASSERT_TRUE(data.optimizer.addEdge(e));
      eset.insert(e);
    }

    const std::vector<g2o::Vector2> before = estimates(data);
    g2o::HyperGraph::VertexSet vset{landmark};
    EXPECT_FALSE(data.optimizer.updateInitialization(vset, eset));
    EXPECT_EQ(-1, data.optimizer.optimize(1, true));
    EXPECT_EQ(before, estimates(data));

    ASSERT_TRUE(data.optimizer.initializeOptimization());
    EXPECT_EQ(1, data.optimizer.optimize(1));
  }
}

// a further edge between two poses does not change the landmarks
TEST(BlockSolver, OnlineEdgeOfPosesWithSchurComplement) {
  std::vector<std::vector<g2o::Vector2>> results;
  for (const bool online : {true, false}) {
    PosesAndLandmarks data(true);
    data.initialize<g2o::OptimizationAlgorithmGaussNewton>();
    ASSERT_EQ(1, data.optimizer.optimize(1));
    auto e = std::make_shared<g2o::EdgeSE2>();
    e->setVertex(0, data.poses[1]);
    e->setVertex(1, data.poses.back());
    e->setMeasurement(g2o::SE2(kNumPoses - 1.5, 0, 0));
    ASSERT_TRUE(data.optimizer.addEdge(e));
    g2o::HyperGraph::VertexSet vset;
    g2o::HyperGraph::EdgeSet eset{e};
    ASSERT_TRUE(online ? data.optimizer.updateInitialization(vset, eset)
                       : data.optimizer.initializeOptimization());
    ASSERT_EQ(1, data.optimizer.optimize(1, online));
    results.push_back(estimates(data));
  }
  for (std::size_t i = 0; i < results[0].size(); ++i)
    EXPECT_TRUE(results[0][i].isApprox(results[1][i], 1e-9)) << i;
}

// a single Gauss-Newton step is the same with and without the Schur complement
TEST(BlockSolver, ConnectedMarginalizedVerticesAreNotSolvedWrongly) {
  PosesAndLandmarks reference(false);
  connectLandmarks(reference);
  reference.initialize<g2o::OptimizationAlgorithmGaussNewton>();
  ASSERT_EQ(1, reference.optimizer.optimize(1));

  PosesAndLandmarks data(true);
  connectLandmarks(data);
  data.initialize<g2o::OptimizationAlgorithmGaussNewton>();
  const std::vector<g2o::Vector2> before = estimates(data);
  const int iterations = data.optimizer.optimize(1);
  const std::vector<g2o::Vector2> after = estimates(data);
  const std::vector<g2o::Vector2> expected =
      iterations == 0 ? before : estimates(reference);
  for (std::size_t i = 0; i < expected.size(); ++i)
    EXPECT_TRUE(after[i].isApprox(expected[i], 1e-9)) << i;
}

// a fixed vertex is not solved for, hence it can be marginalized
TEST(BlockSolver, MarginalizedVertexConnectedToFixedOne) {
  PosesAndLandmarks data(true);
  connectLandmarks(data);
  data.landmarks[1]->setFixed(true);
  data.initialize<g2o::OptimizationAlgorithmGaussNewton>();
  EXPECT_EQ(1, data.optimizer.optimize(1));
}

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

// the edges which are not active must not add blocks to the reduced system
TEST(BlockSolver, SchurComplementIgnoresInactiveEdges) {
  std::vector<std::size_t> blocks;
  std::vector<std::size_t> choleskyNNZ;
  std::vector<std::vector<g2o::Vector2>> points;
  std::vector<std::vector<g2o::Vector3>> poses;
  for (const bool withOutliers : {false, true}) {
    ChainWithOutliers data(withOutliers);
    auto solver = std::make_unique<InspectableBlockSolver>(
        std::make_unique<
            g2o::LinearSolverEigen<g2o::BlockSolverX::PoseMatrixType>>());
    const InspectableBlockSolver* inspect = solver.get();
    data.optimizer.setAlgorithm(
        std::make_shared<g2o::OptimizationAlgorithmGaussNewton>(
            std::move(solver)));
    data.optimizer.setComputeBatchStatistics(true);
    ASSERT_TRUE(data.optimizer.initializeOptimization(0));
    ASSERT_EQ(3, data.optimizer.optimize(3));

    blocks.push_back(inspect->reducedBlocks());
    choleskyNNZ.push_back(data.optimizer.batchStatistics().back().choleskyNNZ);
    points.emplace_back();
    for (const auto& p : data.points) points.back().push_back(p->estimate());
    poses.emplace_back();
    for (const auto& p : data.poses)
      poses.back().push_back(p->estimate().toVector());
  }
  // 7 diagonal blocks, 6 neighbors along the chain and, as point 3 is also
  // observed by the edge of the poses 2 and 5, (2, 4), (2, 5) and (3, 5)
  EXPECT_EQ(16, blocks[0]);
  EXPECT_EQ(blocks[0], blocks[1]);
  EXPECT_GT(choleskyNNZ[0], 0);
  EXPECT_EQ(choleskyNNZ[0], choleskyNNZ[1]);
  for (std::size_t i = 0; i < points[0].size(); ++i)
    EXPECT_TRUE(points[0][i].isApprox(points[1][i], 1e-12)) << i;
  for (std::size_t i = 0; i < poses[0].size(); ++i)
    EXPECT_TRUE(poses[0][i].isApprox(poses[1][i], 1e-12)) << i;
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
