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

#include "g2o/solvers/eigen/linear_solver_block_cholesky.h"

#include <algorithm>
#include <limits>
#include <random>
#include <set>
#include <utility>
#include <vector>

#include "Eigen/Cholesky"
#include "gtest/gtest.h"

#include "g2o/core/sparse_block_matrix.h"

namespace {
/**
 * A random symmetric positive definite system, assembled like the Hessian of a
 * graph with random binary edges. Only the upper triangle is stored.
 */
template <int P>
struct RandomSystem {
  using Block = Eigen::Matrix<double, P, P>;

  RandomSystem(int num_blocks, int num_edges, unsigned int seed)
      : rng(seed), size(num_blocks * P) {
    std::vector<int> indices;
    for (int i = 0; i < num_blocks; ++i) indices.push_back((i + 1) * P);
    A = g2o::SparseBlockMatrix<Block>(indices.data(), indices.data(),
                                      num_blocks, num_blocks);
    std::uniform_int_distribution<int> vertex(0, num_blocks - 1);
    while (static_cast<int>(edges.size()) < num_edges) {
      int i = vertex(rng);
      int j = vertex(rng);
      if (i == j) continue;
      edges.emplace(std::min(i, j), std::max(i, j));
    }
    fillValues();
  }

  //! new random values for the same pattern
  void fillValues() {
    A.clear();
    const int num_blocks = size / P;
    for (int i = 0; i < num_blocks; ++i)
      *A.block(i, i, true) = Block::Identity();
    for (const auto& [i, j] : edges) {
      const Block Ji = randomBlock();
      const Block Jj = randomBlock();
      *A.block(i, i, true) += Ji.transpose() * Ji;
      *A.block(j, j, true) += Jj.transpose() * Jj;
      *A.block(i, j, true) = Ji.transpose() * Jj;
    }
    b = g2o::VectorX::NullaryExpr(size, [this]() { return distribution(rng); });
  }

  Block randomBlock() {
    return Block::NullaryExpr([this]() { return distribution(rng); });
  }

  [[nodiscard]] g2o::MatrixX dense() const {
    g2o::MatrixX result = g2o::MatrixX::Zero(size, size);
    for (int c = 0; c < static_cast<int>(A.blockCols().size()); ++c)
      for (const auto& [r, block] : A.blockCols()[c]) {
        result.block(r * P, c * P, P, P) = *block;
        result.block(c * P, r * P, P, P) = block->transpose();
      }
    return result;
  }

  std::mt19937 rng;
  std::normal_distribution<double> distribution;
  int size;
  std::set<std::pair<int, int>> edges;
  g2o::SparseBlockMatrix<Block> A;
  g2o::VectorX b;
};

template <int P>
void expectSolution(
    g2o::LinearSolverBlockCholesky<Eigen::Matrix<double, P, P>>& solver,
    RandomSystem<P>& system) {
  const g2o::VectorX expected = system.dense().llt().solve(system.b);
  g2o::VectorX x = g2o::VectorX::Zero(system.size);
  g2o::VectorX b = system.b;
  ASSERT_TRUE(solver.solve(system.A, x.data(), b.data()));
  EXPECT_TRUE(x.isApprox(expected, 1e-8));
  EXPECT_EQ(system.b, b);
}
}  // namespace

template <typename T>
class BlockCholesky : public testing::Test {
 public:
  static constexpr int kDim = T::value;
  g2o::LinearSolverBlockCholesky<Eigen::Matrix<double, kDim, kDim>> solver;
};
using BlockDimensions = ::testing::Types<std::integral_constant<int, 2>,
                                         std::integral_constant<int, 3>,
                                         std::integral_constant<int, 6>>;
TYPED_TEST_SUITE(BlockCholesky, BlockDimensions, );

TYPED_TEST(BlockCholesky, RandomPattern) {
  for (const int num_edges : {0, 20, 80, 300}) {
    RandomSystem<TestFixture::kDim> system(40, num_edges, 42 + num_edges);
    this->solver.init();
    expectSolution(this->solver, system);
  }
}

TYPED_TEST(BlockCholesky, ChangedValues) {
  RandomSystem<TestFixture::kDim> system(30, 60, 1);
  for (int i = 0; i < 4; ++i) {
    expectSolution(this->solver, system);
    system.fillValues();
  }
}

TYPED_TEST(BlockCholesky, ChangedPattern) {
  RandomSystem<TestFixture::kDim> small(10, 15, 2);
  RandomSystem<TestFixture::kDim> large(35, 90, 3);
  RandomSystem<TestFixture::kDim> other(35, 40, 4);
  for (auto* system : {&small, &large, &other, &small}) {
    this->solver.init();
    expectSolution(this->solver, *system);
  }
}

TYPED_TEST(BlockCholesky, SolutionInPlace) {
  RandomSystem<TestFixture::kDim> system(20, 40, 5);
  const g2o::VectorX expected = system.dense().llt().solve(system.b);
  g2o::VectorX x = system.b;
  ASSERT_TRUE(this->solver.solve(system.A, x.data(), x.data()));
  EXPECT_TRUE(x.isApprox(expected, 1e-8));
}

TYPED_TEST(BlockCholesky, NotPositiveDefinite) {
  constexpr int kDim = TestFixture::kDim;
  RandomSystem<kDim> system(20, 40, 6);
  g2o::VectorX x = g2o::VectorX::Zero(system.size);
  const double nan = std::numeric_limits<double>::quiet_NaN();

  // fail at different stages of the decomposition
  for (int i = 0; i < 20; ++i) {
    for (const double value : {-1e6, nan}) {
      auto& diagonal = *system.A.block(i, i);
      const double valid_value = diagonal(kDim - 1, kDim - 1);
      diagonal(kDim - 1, kDim - 1) = value;
      EXPECT_FALSE(this->solver.solve(system.A, x.data(), system.b.data()));
      diagonal(kDim - 1, kDim - 1) = valid_value;
      expectSolution(this->solver, system);
    }
  }

  // NaN outside of the diagonal blocks
  for (const auto& [i, j] : system.edges) {
    auto& block = *system.A.block(i, j);
    const double valid_value = block(0, 0);
    block(0, 0) = nan;
    EXPECT_FALSE(this->solver.solve(system.A, x.data(), system.b.data()));
    block(0, 0) = valid_value;
    expectSolution(this->solver, system);
  }
}

TYPED_TEST(BlockCholesky, Inverse) {
  constexpr int kDim = TestFixture::kDim;
  RandomSystem<kDim> system(15, 25, 7);
  const g2o::MatrixX inverse = system.dense().inverse();

  double** blocks = nullptr;
  ASSERT_TRUE(this->solver.solveBlocks(blocks, system.A));
  for (int i = 0; i < 15; ++i) {
    const g2o::MatrixX::MapType actual(blocks[i], kDim, kDim);
    EXPECT_TRUE(
        actual.isApprox(inverse.block(i * kDim, i * kDim, kDim, kDim), 1e-8))
        << "block " << i;
  }
  this->solver.deallocateBlocks(system.A, blocks);

  std::vector<std::pair<int, int>> pattern;
  for (int r = 0; r < 15; ++r)
    for (int c = 0; c < 15; ++c) pattern.emplace_back(r, c);
  g2o::SparseBlockMatrixX spinv;
  ASSERT_TRUE(this->solver.solvePattern(spinv, pattern, system.A));
  for (const auto& [r, c] : pattern) {
    EXPECT_LT(
        (*spinv.block(r, c) - inverse.block(r * kDim, c * kDim, kDim, kDim))
            .norm(),
        1e-8 * inverse.norm())
        << "block " << r << " " << c;
  }
}
