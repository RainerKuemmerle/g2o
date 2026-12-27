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
#include <vector>

#include "Eigen/Core"
#include "gtest/gtest.h"

#include "g2o/core/block_solver.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/solvers/eigen/linear_solver_eigen.h"
#include "g2o/stuff/misc.h"
#include "g2o/types/slam2d/edge_se2.h"
#include "g2o/types/slam2d/edge_se2_pointxy.h"
#include "g2o/types/slam2d/vertex_point_xy.h"
#include "g2o/types/slam2d/vertex_se2.h"

namespace {

using BlockSolver = g2o::BlockSolverX;

std::unique_ptr<g2o::LinearSolver<BlockSolver::PoseMatrixType>> linearSolver() {
  return std::make_unique<
      g2o::LinearSolverEigen<BlockSolver::PoseMatrixType>>();
}

class LevenbergForTests : public g2o::OptimizationAlgorithmLevenberg {
 public:
  using g2o::OptimizationAlgorithmLevenberg::computeLambdaInit;
  using g2o::OptimizationAlgorithmLevenberg::dampingDiagonal_;
  using g2o::OptimizationAlgorithmLevenberg::OptimizationAlgorithmLevenberg;
  using g2o::OptimizationAlgorithmLevenberg::updateDampingDiagonal;
};

class SolverWithoutDiagonal : public BlockSolver {
 public:
  using BlockSolver::BlockSolver;
  bool addToDiagonal(const double* values, bool backup) override {
    return g2o::Solver::addToDiagonal(values, backup);
  }
};

/**
 * Poses at the identity which are connected to a fixed pose. The measurement
 * moves them by one along x, hence their Hessian is the information matrix and
 * one step moves x by H / (H + lambda D).
 */
class LevenbergDamping : public ::testing::Test {
 protected:
  void SetUp() override {
    auto solver = std::make_unique<BlockSolver>(linearSolver());
    solver_ = solver.get();
    setAlgorithm(std::move(solver));
    addPose(0)->setFixed(true);
  }

  void setAlgorithm(std::unique_ptr<g2o::Solver> solver) {
    algorithm_ = std::make_shared<LevenbergForTests>(std::move(solver));
    optimizer_.setAlgorithm(algorithm_);
  }

  std::shared_ptr<g2o::VertexSE2> addPose(int id) {
    auto v = std::make_shared<g2o::VertexSE2>();
    v->setId(id);
    v->setEstimate(g2o::SE2());
    optimizer_.addVertex(v);
    return v;
  }

  std::shared_ptr<g2o::EdgeSE2> addPoseWithEdge(int id, double information) {
    auto e = std::make_shared<g2o::EdgeSE2>();
    e->setVertex(0, optimizer_.vertex(0));
    e->setVertex(1, addPose(id));
    e->setMeasurement(g2o::SE2(1., 0., 0.));
    e->setInformation(information * g2o::EdgeSE2::InformationType::Identity());
    optimizer_.addEdge(e);
    return e;
  }

  double x(int id) {
    return std::static_pointer_cast<g2o::VertexSE2>(optimizer_.vertex(id))
        ->estimate()
        .translation()
        .x();
  }

  void optimizeOnce() {
    optimizer_.initializeOptimization();
    ASSERT_EQ(optimizer_.optimize(1), 1);
  }

  g2o::SparseOptimizer optimizer_;
  std::shared_ptr<LevenbergForTests> algorithm_;
  BlockSolver* solver_ = nullptr;
};

TEST_F(LevenbergDamping, IdentityIsTheDefault) {
  EXPECT_EQ(algorithm_->damping(), g2o::Damping::kIdentity);
  addPoseWithEdge(1, 1.);
  addPoseWithEdge(2, 1e9);
  optimizeOnce();
  EXPECT_DOUBLE_EQ(algorithm_->computeLambdaInit(), 1e-5 * 1e9);
  // the large information damps the other pose as well
  EXPECT_NEAR(x(1), 1. / (1. + 1e4), 1e-9);
}

TEST_F(LevenbergDamping, DiagonalIsInvariantToTheInformation) {
  algorithm_->setDamping(g2o::Damping::kDiagonal);
  addPoseWithEdge(1, 1.);
  addPoseWithEdge(2, 1e9);
  optimizeOnce();
  EXPECT_NEAR(x(1), 1. / (1. + 1e-4), 1e-9);
  EXPECT_NEAR(x(2), 1. / (1. + 1e-4), 1e-9);
}

TEST_F(LevenbergDamping, Formula) {
  algorithm_->setDamping(g2o::Damping::kDiagonal);
  addPoseWithEdge(1, 4.);
  addPoseWithEdge(2, 1e-10);
  addPoseWithEdge(3, 0.);
  optimizeOnce();
  EXPECT_DOUBLE_EQ(algorithm_->computeLambdaInit(), 1e-4);
  const double s = (1. + 1e-5) * (1. + 1e-5);
  ASSERT_EQ(algorithm_->dampingDiagonal_.size(), 9U);
  EXPECT_DOUBLE_EQ(algorithm_->dampingDiagonal_[0], 4.);
  EXPECT_DOUBLE_EQ(algorithm_->dampingDiagonal_[3], 1e-6 * s);  // clamped
  EXPECT_DOUBLE_EQ(algorithm_->dampingDiagonal_[6], 1e-6);      // zero
  EXPECT_NEAR(x(2), 1e-10 / (1e-10 + 1e-4 * 1e-6 * s), 1e-9);
  EXPECT_DOUBLE_EQ(x(3), 0.);

  algorithm_->setUserLambdaInit(42.);
  EXPECT_DOUBLE_EQ(algorithm_->computeLambdaInit(), 42.);
}

TEST_F(LevenbergDamping, ScaleIsFixedAtTheFirstIteration) {
  algorithm_->setDamping(g2o::Damping::kDiagonal);
  auto e = addPoseWithEdge(1, 1e4);
  optimizeOnce();
  e->setInformation(1e-3 * g2o::EdgeSE2::InformationType::Identity());
  algorithm_->updateLinearSystem();
  algorithm_->updateDampingDiagonal(false);
  EXPECT_DOUBLE_EQ(algorithm_->dampingDiagonal_[0], 1e-6 * 101. * 101.);
  // a new call of optimize() starts again
  optimizeOnce();
  EXPECT_DOUBLE_EQ(algorithm_->dampingDiagonal_[0], 1e-3);
}

TEST_F(LevenbergDamping, Property) {
  EXPECT_TRUE(algorithm_->updatePropertiesFromString("damping=diagonal"));
  EXPECT_EQ(algorithm_->damping(), g2o::Damping::kDiagonal);
  // an unknown value is ignored
  algorithm_->updatePropertiesFromString("damping=foo");
  EXPECT_EQ(algorithm_->damping(), g2o::Damping::kDiagonal);
  EXPECT_TRUE(algorithm_->updatePropertiesFromString("damping=identity"));
  EXPECT_EQ(algorithm_->damping(), g2o::Damping::kIdentity);
}

TEST_F(LevenbergDamping, SolverWithoutSupport) {
  setAlgorithm(std::make_unique<SolverWithoutDiagonal>(linearSolver()));
  algorithm_->setDamping(g2o::Damping::kDiagonal);
  addPoseWithEdge(1, 1.);
  optimizer_.initializeOptimization();
  EXPECT_EQ(optimizer_.optimize(10), 0);
  EXPECT_EQ(x(1), 0.);
}

/**
 * A circle of poses observing landmarks, all measurements being exact and the
 * initial estimate being perturbed.
 */
class LevenbergSlam : public ::testing::TestWithParam<bool> {
 protected:
  void SetUp() override {
    auto solver = std::make_unique<BlockSolver>(linearSolver());
    solver_ = solver.get();
    algorithm_ = std::make_shared<LevenbergForTests>(std::move(solver));
    optimizer_.setAlgorithm(algorithm_);

    constexpr int kNumPoses = 8;
    std::vector<g2o::SE2> truth;
    for (int i = 0; i < kNumPoses; ++i) {
      const double angle = 2. * g2o::const_pi() * i / kNumPoses;
      truth.emplace_back(5. * std::cos(angle), 5. * std::sin(angle), angle);
      auto v = std::make_shared<g2o::VertexSE2>();
      v->setId(i);
      v->setFixed(i == 0);
      const double noise = i == 0 ? 0. : (i % 2 ? 0.3 : -0.3);
      v->setEstimate(truth[i] * g2o::SE2(noise, -noise, noise));
      optimizer_.addVertex(v);
    }
    for (int i = 0; i < kNumPoses; ++i) {
      auto e = std::make_shared<g2o::EdgeSE2>();
      e->setVertex(0, optimizer_.vertex(i));
      e->setVertex(1, optimizer_.vertex((i + 1) % kNumPoses));
      e->setMeasurement(truth[i].inverse() * truth[(i + 1) % kNumPoses]);
      e->setInformation(g2o::EdgeSE2::InformationType::Identity());
      optimizer_.addEdge(e);
    }
    if (!GetParam()) return;  // without landmarks
    for (int l = 0; l < 3; ++l) {
      const g2o::Vector2 point(l - 1., 0.5 * l);
      auto v = std::make_shared<g2o::VertexPointXY>();
      v->setId(kNumPoses + l);
      v->setEstimate(point + g2o::Vector2(0.4, -0.2));
      v->setMarginalized(true);
      optimizer_.addVertex(v);
      for (int i = 0; i < kNumPoses; ++i) {
        auto e = std::make_shared<g2o::EdgeSE2PointXY>();
        e->setVertex(0, optimizer_.vertex(i));
        e->setVertex(1, v);
        e->setMeasurement(truth[i].inverse() * point);
        e->setInformation(g2o::EdgeSE2PointXY::InformationType::Identity());
        optimizer_.addEdge(e);
      }
    }
  }

  std::vector<double> hessianDiagonal() {
    std::vector<double> result;
    for (auto* v : optimizer_.indexMapping())
      for (int i = 0; i < v->dimension(); ++i)
        result.push_back(v->hessianMap()(i, i));
    return result;
  }

  g2o::SparseOptimizer optimizer_;
  std::shared_ptr<LevenbergForTests> algorithm_;
  BlockSolver* solver_ = nullptr;
};

TEST_P(LevenbergSlam, DiagonalConverges) {
  algorithm_->setDamping(g2o::Damping::kDiagonal);
  optimizer_.initializeOptimization();
  optimizer_.optimize(30);
  optimizer_.computeActiveErrors();
  EXPECT_NEAR(optimizer_.activeChi2(), 0., 1e-8);
}

TEST_P(LevenbergSlam, AddToDiagonalAndRestore) {
  optimizer_.initializeOptimization();
  optimizer_.optimize(1);
  algorithm_->updateLinearSystem();
  const std::vector<double> before = hessianDiagonal();
  std::vector<double> values(solver_->vectorSize());
  ASSERT_EQ(values.size(), before.size());
  for (size_t i = 0; i < values.size(); ++i) values[i] = 0.1 * (i + 1);

  ASSERT_TRUE(solver_->addToDiagonal(values.data(), true));
  const std::vector<double> damped = hessianDiagonal();
  for (size_t i = 0; i < values.size(); ++i)
    EXPECT_DOUBLE_EQ(damped[i], before[i] + values[i]) << i;
  solver_->restoreDiagonal();
  EXPECT_EQ(hessianDiagonal(), before);
}

INSTANTIATE_TEST_SUITE_P(Levenberg, LevenbergSlam, ::testing::Bool(),
                         [](const auto& info) {
                           return info.param ? "Landmarks" : "PosesOnly";
                         });

}  // namespace
