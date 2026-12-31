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
#include <random>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "g2o/core/base_binary_edge.h"
#include "g2o/core/base_vertex.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/optimization_algorithm.h"
#include "g2o/core/optimization_algorithm_factory.h"
#include "g2o/core/optimization_algorithm_property.h"
#include "g2o/core/sparse_block_matrix.h"
#include "g2o/core/sparse_optimizer.h"

namespace {
//! a point in a D dimensional space
template <int D>
class VertexPoint : public g2o::BaseVertex<VertexPoint<D>, D, g2o::VectorN<D>> {
 public:
  void oplusImpl(const g2o::VectorX::MapType& update) {
    this->estimate_ += update.template head<D>();
  }
};

//! non-linear measurement of the first dimensions of the difference
template <int D, int DimI, int DimJ>
class EdgeDifference
    : public g2o::BaseBinaryEdge<D, g2o::VectorN<D>, VertexPoint<DimI>,
                                 VertexPoint<DimJ>> {
 public:
  // The noise of a numeric Jacobian would hide differences of the solvers.
  bool evaluate(bool withJacobians) override {
    this->error_ = value(delta()) - this->measurement_;
    if (!withJacobians) return true;

    const g2o::VectorN<D> derivative = 1. + 0.1 * delta().array().cos();
    this->jacobianOplusXi_.setZero();
    this->jacobianOplusXj_.setZero();
    this->jacobianOplusXi_.template leftCols<D>().diagonal() = -derivative;
    this->jacobianOplusXj_.template leftCols<D>().diagonal() = derivative;
    return true;
  }
  bool setMeasurementFromState() override {
    this->measurement_ = value(delta());
    return true;
  }

 private:
  g2o::VectorN<D> delta() const {
    return this->template vertexXnRaw<1>()->estimate().template head<D>() -
           this->template vertexXnRaw<0>()->estimate().template head<D>();
  }
  static g2o::VectorN<D> value(const g2o::VectorN<D>& delta) {
    return delta + 0.1 * delta.array().sin().matrix();
  }
};

/**
 * Random poses and landmarks. The first pose is fixed, the landmarks are
 * marginalized.
 */
template <int P, int L>
class RandomGraph {
 public:
  static constexpr int kNumPoses = 12;
  static constexpr int kNumLandmarks = 20;

  explicit RandomGraph(const std::string& algorithm) {
    g2o::OptimizationAlgorithmProperty property;
    std::shared_ptr<g2o::OptimizationAlgorithm> solver =
        g2o::OptimizationAlgorithmFactory::instance().construct(algorithm,
                                                                property);
    EXPECT_NE(nullptr, solver) << algorithm;
    optimizer.setAlgorithm(solver);

    for (int i = 0; i < kNumPoses; ++i) addVertex<P>(i)->setFixed(i == 0);
    for (int i = 0; i < kNumLandmarks; ++i)
      addVertex<L>(kNumPoses + i)->setMarginalized(true);

    for (int i = 0; i < kNumPoses; ++i) {
      if (i > 0) addEdge<P, P, P>(i - 1, i);
      if (i > 4) addEdge<P, P, P>(i - 5, i);  // loop closures
      for (int k = 0; k < 4; ++k)
        addEdge<L, P, L>(i, kNumPoses + ((3 * i + k) % kNumLandmarks));
    }

    // disturb the initial estimate
    for (int i = 1; i < kNumPoses + kNumLandmarks; ++i) {
      auto vertex = optimizer.vertex(i);
      g2o::VectorX update = randomVector(vertex->dimension(), 0.2);
      vertex->oplus(g2o::VectorX::MapType(update.data(), update.size()));
    }
  }

  bool optimize(int iterations) {
    return optimizer.initializeOptimization() &&
           optimizer.optimize(iterations) == iterations;
  }

  g2o::SparseOptimizer optimizer;

 private:
  g2o::VectorX randomVector(int size, double sigma) {
    return g2o::VectorX::NullaryExpr(
        size, [&]() { return sigma * distribution_(rng_); });
  }

  template <int D>
  std::shared_ptr<VertexPoint<D>> addVertex(int id) {
    auto vertex = std::make_shared<VertexPoint<D>>();
    vertex->setId(id);
    vertex->setEstimate(randomVector(D, 2.));
    optimizer.addVertex(vertex);
    return vertex;
  }

  template <int D, int DimI, int DimJ>
  void addEdge(int i, int j) {
    auto edge = std::make_shared<EdgeDifference<D, DimI, DimJ>>();
    edge->vertices()[0] = optimizer.vertex(i);
    edge->vertices()[1] = optimizer.vertex(j);
    edge->setInformation(
        EdgeDifference<D, DimI, DimJ>::InformationType::Identity());
    edge->setMeasurementFromState();
    edge->setMeasurement(edge->measurement() + randomVector(D, 0.05));
    optimizer.addEdge(edge);
  }

  std::mt19937 rng_{42};
  std::normal_distribution<double> distribution_;
};

/**
 * The algorithm working on blocks has to provide the same result as the one
 * working on scalars.
 */
template <int P, int L>
void compareAlgorithms() {
  const std::string size = "_fix" + std::to_string(P) + "_" + std::to_string(L);
  for (const std::string method : {"gn", "lm"}) {
    SCOPED_TRACE(method + size);
    RandomGraph<P, L> expected(method + size);
    RandomGraph<P, L> actual(method + size + "_block_eigen");

    // Levenberg takes arbitrary steps due to round-off errors after converging
    ASSERT_TRUE(expected.optimize(4));
    ASSERT_TRUE(actual.optimize(4));
    EXPECT_GT(expected.optimizer.chi2(), 0.);
    EXPECT_NEAR(expected.optimizer.chi2(), actual.optimizer.chi2(),
                1e-8 * expected.optimizer.chi2());
    for (const auto& [id, vertex] : expected.optimizer.vertices()) {
      std::vector<double> expected_estimate;
      std::vector<double> actual_estimate;
      expected.optimizer.vertex(id)->getEstimateData(expected_estimate);
      actual.optimizer.vertex(id)->getEstimateData(actual_estimate);
      ASSERT_EQ(expected_estimate.size(), actual_estimate.size());
      for (size_t i = 0; i < expected_estimate.size(); ++i)
        EXPECT_NEAR(expected_estimate[i], actual_estimate[i], 1e-10)
            << "vertex " << id;
    }

    g2o::SparseBlockMatrixX expected_marginals;
    g2o::SparseBlockMatrixX actual_marginals;
    const std::vector<std::pair<int, int>> pattern = {{0, 0}, {3, 3}, {2, 7}};
    ASSERT_TRUE(
        expected.optimizer.computeMarginals(expected_marginals, pattern));
    ASSERT_TRUE(actual.optimizer.computeMarginals(actual_marginals, pattern));
    for (const auto& [row, col] : pattern) {
      ASSERT_NE(nullptr, actual_marginals.block(row, col));
      EXPECT_TRUE(actual_marginals.block(row, col)->isApprox(
          *expected_marginals.block(row, col), 1e-8))
          << "block " << row << " " << col;
    }
  }
}
}  // namespace

TEST(BlockCholeskyAlgorithms, Fix3_2) { compareAlgorithms<3, 2>(); }
TEST(BlockCholeskyAlgorithms, Fix6_3) { compareAlgorithms<6, 3>(); }
TEST(BlockCholeskyAlgorithms, Fix7_3) { compareAlgorithms<7, 3>(); }
