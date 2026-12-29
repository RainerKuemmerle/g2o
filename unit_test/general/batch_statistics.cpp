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
#include <regex>
#include <sstream>
#include <string>

#include "gtest/gtest.h"
#include "unit_test/test_helper/allocate_optimizer.h"

#include "g2o/core/batch_stats.h"
#include "g2o/core/block_solver.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/hyper_graph.h"
#include "g2o/core/hyper_graph_action.h"
#include "g2o/core/optimization_algorithm_dogleg.h"
#include "g2o/core/optimization_algorithm_gauss_newton.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/core/sparse_block_matrix.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/solvers/pcg/linear_solver_pcg.h"
#include "g2o/types/slam2d/edge_se2.h"
#include "g2o/types/slam2d/edge_se2_pointxy.h"
#include "g2o/types/slam2d/se2.h"
#include "g2o/types/slam2d/vertex_point_xy.h"
#include "g2o/types/slam2d/vertex_se2.h"

namespace {
std::string extractValue(const std::string& input, const std::string& field) {
  const std::regex field_regex("(" + field + ")= ([^\t]*)");
  std::smatch match;
  if (!std::regex_search(input, match, field_regex)) {
    return "";
  }
  if (match.size() != 3) {
    return "";
  }
  return match[2].str();
}
}  // namespace

TEST(General, BatchStatisticsOutput) {
  g2o::G2OBatchStatistics stats;

  std::ostringstream output_stream;
  stats.iteration = 42;
  stats.choleskyNNZ = 1001;
  stats.timeMarginals = 12.1;
  stats.levenbergIterations = 4;
  output_stream << stats;

  EXPECT_EQ("42", extractValue(output_stream.str(), "iteration"));
  EXPECT_EQ("1001", extractValue(output_stream.str(), "choleskyNNZ"));
  EXPECT_EQ("12.1", extractValue(output_stream.str(), "timeMarginals"));
  EXPECT_EQ("4", extractValue(output_stream.str(), "levenbergIterations"));
}

namespace {
constexpr double kSeed = 1000.;

//! adds kSeed to the statistics every time the errors are computed
class SeedStatistics : public g2o::HyperGraphAction {
 public:
  bool operator()(const g2o::HyperGraph&, Parameters&) override {
    g2o::G2OBatchStatistics* stats = g2o::G2OBatchStatistics::globalStats();
    if (!stats) return true;
    ++calls;
    stats->timeResiduals += kSeed;
    stats->timeQuadraticForm += kSeed;
    stats->timeSchurComplement += kSeed;
    stats->timeNumericDecomposition += kSeed;
    stats->timeLinearSolution += kSeed;
    stats->timeLinearSolver += kSeed;
    stats->timeUpdate += kSeed;
    stats->iterationsLinearSolver += 1000;
    return true;
  }
  int calls = 0;
};

//! stops the optimization after the given iteration
class StopAfter : public g2o::HyperGraphAction {
 public:
  explicit StopAfter(g2o::SparseOptimizer& optimizer) : optimizer_(optimizer) {}
  bool operator()(const g2o::HyperGraph&, Parameters& params) override {
    if (static_cast<ParametersIteration&>(params).iteration == 1)
      optimizer_.setForceStop(true);
    return true;
  }

 private:
  g2o::SparseOptimizer& optimizer_;
};

void createPoseGraph(g2o::SparseOptimizer& optimizer) {
  for (int i = 0; i < 4; ++i) {
    auto v = std::make_shared<g2o::VertexSE2>();
    v->setId(i);
    v->setFixed(i == 0);
    optimizer.addVertex(v);
    if (i == 0) continue;
    auto e = std::make_shared<g2o::EdgeSE2>();
    e->setVertex(0, optimizer.vertex(i - 1));
    e->setVertex(1, v);
    e->setMeasurement(g2o::SE2(1., 0.5, 0.3));
    e->setInformation(g2o::Matrix3::Identity());
    optimizer.addEdge(e);
  }
  // marginalized, hence the Schur complement is computed
  auto landmark = std::make_shared<g2o::VertexPointXY>();
  landmark->setId(4);
  landmark->setMarginalized(true);
  optimizer.addVertex(landmark);
  for (int i = 1; i < 3; ++i) {
    auto e = std::make_shared<g2o::EdgeSE2PointXY>();
    e->setVertex(0, optimizer.vertex(i));
    e->setVertex(1, landmark);
    e->setMeasurement(g2o::Vector2(1., 1.));
    e->setInformation(g2o::Matrix2::Identity());
    optimizer.addEdge(e);
  }
}

using PcgBlockSolver = g2o::BlockSolver<g2o::BlockSolverTraits<-1, -1>>;

std::unique_ptr<PcgBlockSolver> createPcgSolver() {
  return std::make_unique<PcgBlockSolver>(
      std::make_unique<g2o::LinearSolverPCG<PcgBlockSolver::PoseMatrixType>>());
}

//! the values written by the parts of an iteration must not replace others
void expectSums(g2o::SparseOptimizer& optimizer, bool pcg) {
  createPoseGraph(optimizer);
  auto seed = std::make_shared<SeedStatistics>();
  optimizer.addComputeErrorAction(seed);
  optimizer.setComputeBatchStatistics(true);
  ASSERT_TRUE(optimizer.initializeOptimization());
  ASSERT_EQ(optimizer.optimize(1), 1);
  ASSERT_EQ(optimizer.batchStatistics().size(), 1U);
  const g2o::G2OBatchStatistics& stats = optimizer.batchStatistics()[0];
  // every seed has to be still part of the sums
  const double expected = kSeed * seed->calls;
  EXPECT_GE(stats.timeResiduals, expected);
  EXPECT_GE(stats.timeQuadraticForm, expected);
  EXPECT_GE(stats.timeSchurComplement, expected);
  EXPECT_GE(stats.timeLinearSolution, expected);
  EXPECT_GE(stats.timeLinearSolver, expected);
  EXPECT_GE(stats.timeUpdate, expected);
  if (pcg)
    EXPECT_GT(stats.iterationsLinearSolver, 1000 * seed->calls);
  else
    EXPECT_GE(stats.timeNumericDecomposition, expected);
}
}  // namespace

TEST(General, BatchStatisticsSumsGaussNewton) {
  g2o::SparseOptimizer optimizer;
  optimizer.setAlgorithm(
      std::make_shared<g2o::OptimizationAlgorithmGaussNewton>(
          createPcgSolver()));
  expectSums(optimizer, true);
}

TEST(General, BatchStatisticsSumsLevenberg) {
  g2o::SparseOptimizer optimizer;
  optimizer.setAlgorithm(
      std::make_shared<g2o::OptimizationAlgorithmLevenberg>(createPcgSolver()));
  expectSums(optimizer, true);
}

TEST(General, BatchStatisticsSumsDogleg) {
  g2o::SparseOptimizer optimizer;
  optimizer.setAlgorithm(
      std::make_shared<g2o::OptimizationAlgorithmDogleg>(createPcgSolver()));
  expectSums(optimizer, true);
}

TEST(General, BatchStatisticsSumsCholesky) {
  auto optimizer = g2o::internal::createLmOptimizerForTests();
  expectSums(*optimizer, false);
}

TEST(General, BatchStatisticsOfIterationsRun) {
  auto optimizer = g2o::internal::createOptimizerForTests();
  createPoseGraph(*optimizer);
  optimizer->setComputeBatchStatistics(true);
  ASSERT_TRUE(optimizer->initializeOptimization());
  optimizer->addPostIterationAction(std::make_shared<StopAfter>(*optimizer));
  ASSERT_EQ(optimizer->optimize(10), 2);
  ASSERT_EQ(optimizer->batchStatistics().size(), 2U);
  for (int i = 0; i < 2; ++i)
    EXPECT_EQ(optimizer->batchStatistics()[i].iteration, i);
}

TEST(General, BatchStatisticsMarginals) {
  auto optimizer = g2o::internal::createOptimizerForTests();
  createPoseGraph(*optimizer);
  optimizer->setComputeBatchStatistics(true);
  ASSERT_TRUE(optimizer->initializeOptimization());
  ASSERT_EQ(optimizer->optimize(2), 2);
  // nobody else writes into the statistics of this optimizer
  EXPECT_EQ(g2o::G2OBatchStatistics::globalStats(), nullptr);

  optimizer->batchStatistics().back().timeMarginals = kSeed;
  g2o::SparseBlockMatrix<g2o::MatrixX> spinv;
  ASSERT_TRUE(optimizer->computeMarginals(spinv, optimizer->vertex(1).get()));
  EXPECT_GT(optimizer->batchStatistics().back().timeMarginals, kSeed);
  EXPECT_EQ(g2o::G2OBatchStatistics::globalStats(), nullptr);
}
