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

#include "g2o/core/sparse_block_matrix.h"

#include <array>
#include <iostream>
#include <memory>
#include <type_traits>
#include <utility>

#include "gtest/gtest.h"

namespace {
using SparseBlockMatrixX = g2o::SparseBlockMatrix<g2o::MatrixX>;
}

std::ostream& operator<<(std::ostream& os,
                         const SparseBlockMatrixX::SparseMatrixBlock& m) {
  for (int i = 0; i < m.rows(); ++i) {
    for (int j = 0; j < m.cols(); ++j) os << m(i, j) << " ";
    os << std::endl;
  }
  return os;
}

TEST(General, SparseBlockMatrix) {
  auto fill_block = [](g2o::MatrixX& b) {
    for (int i = 0; i < b.rows(); ++i)
      for (int j = 0; j < b.cols(); ++j) {
        b(i, j) = i * b.cols() + j;
      }
  };

  int rcol[] = {3, 6, 8, 12};
  int ccol[] = {2, 4, 13};
  auto* M = new SparseBlockMatrixX(rcol, ccol, 4, 3);

  SparseBlockMatrixX::SparseMatrixBlock* b = M->block(0, 0, true);
  EXPECT_EQ(3, b->rows());
  EXPECT_EQ(2, b->cols());
  fill_block(*b);

  b = M->block(0, 2, true);
  EXPECT_EQ(3, b->rows());
  EXPECT_EQ(9, b->cols());
  fill_block(*b);

  b = M->block(3, 2, true);
  EXPECT_EQ(4, b->rows());
  EXPECT_EQ(9, b->cols());
  fill_block(*b);

  auto Ms = M->added();
  const bool addResult = M->add(*Ms);
  EXPECT_TRUE(addResult);
  EXPECT_EQ(Ms->rows(), M->rows());
  EXPECT_EQ(Ms->cols(), M->cols());

  auto Mt = M->transposed<g2o::MatrixX>();
  EXPECT_EQ(M->rows(), Mt->cols());
  EXPECT_EQ(M->cols(), Mt->rows());
  // cerr << *Mt << endl;

  SparseBlockMatrixX* Mp = nullptr;
  M->multiply(Mp, Mt.get());
  ASSERT_NE(Mp, nullptr);

  int iperm[] = {3, 2, 1, 0};
  SparseBlockMatrixX* PMp = nullptr;
  bool symPermResult = Mp->symmPermutation(PMp, iperm, false);
  ASSERT_TRUE(symPermResult);
  // cerr << *PMp << endl;

  PMp->clear(true);
  Mp->block(3, 0)->fill(0.);
  symPermResult = Mp->symmPermutation(PMp, iperm, true);
  ASSERT_TRUE(symPermResult);
  // cerr << *PMp << endl;
}

namespace {
// Layout with 2x2 blocks of size 2x2
std::unique_ptr<SparseBlockMatrixX> createSmallMatrix() {
  const std::array<int, 2> indices = {2, 4};
  return std::make_unique<SparseBlockMatrixX>(indices.data(), indices.data(), 2,
                                              2);
}
}  // namespace

TEST(General, SparseBlockMatrixOwnership) {
  // The blocks are owned by the matrix, a shallow copy must not be possible.
  static_assert(!std::is_copy_constructible_v<SparseBlockMatrixX>);
  static_assert(!std::is_copy_assignable_v<SparseBlockMatrixX>);
  static_assert(std::is_move_constructible_v<SparseBlockMatrixX>);
  static_assert(std::is_move_assignable_v<SparseBlockMatrixX>);
  // std::vector<Map> only moves its elements while growing if the map either
  // has a noexcept move or is not copy constructible. The former does not hold
  // for MSVC. If the latter is violated, then compiling fails with MSVC.
  static_assert(!std::is_copy_constructible_v<SparseBlockMatrixX::IntBlockMap>);
  static_assert(!std::is_copy_constructible_v<
                g2o::SparseBlockMatrixHashMap<g2o::MatrixX>::SparseColumn>);

  auto matrix = createSmallMatrix();
  auto* block = matrix->block(0, 1, true);
  block->fill(3.);

  // growing keeps the address of the blocks, the solvers map their memory
  for (int i = 0; i < 100; ++i) matrix->blockCols().emplace_back();
  EXPECT_EQ(block, matrix->block(0, 1));

  SparseBlockMatrixX moved(std::move(*matrix));
  matrix.reset();
  EXPECT_EQ(block, moved.block(0, 1));
  EXPECT_DOUBLE_EQ(12., moved.block(0, 1)->sum());
}

TEST(General, SparseBlockMatrixBlockAccess) {
  auto matrix = createSmallMatrix();
  EXPECT_EQ(nullptr, matrix->block(1, 1));
  EXPECT_EQ(0, matrix->nonZeroBlocks());
  auto* block = matrix->block(1, 1, true);
  ASSERT_NE(nullptr, block);
  EXPECT_DOUBLE_EQ(0., block->norm());
  EXPECT_EQ(1, matrix->nonZeroBlocks());

  block->fill(1.);
  matrix->clear();
  EXPECT_EQ(block, matrix->block(1, 1));
  EXPECT_DOUBLE_EQ(0., block->norm());
  matrix->clear(true);
  EXPECT_EQ(0, matrix->nonZeroBlocks());
}

TEST(General, SparseBlockMatrixClone) {
  auto matrix = createSmallMatrix();
  matrix->block(0, 0, true)->fill(2.);
  std::unique_ptr<SparseBlockMatrixX> copy(matrix->clone());
  matrix->block(0, 0)->fill(5.);
  matrix.reset();
  ASSERT_EQ(1, copy->nonZeroBlocks());
  EXPECT_DOUBLE_EQ(8., copy->block(0, 0)->sum());
}

TEST(General, SparseBlockMatrixTakePatternFromHash) {
  auto matrix = createSmallMatrix();
  g2o::SparseBlockMatrixHashMap<g2o::MatrixX> hash_map(
      matrix->rowBlockIndices(), matrix->colBlockIndices());
  hash_map.blockCols().resize(2);
  const auto* b1 = hash_map.addBlock(1, 1, true);
  const auto* b0 = hash_map.addBlock(0, 1, true);
  EXPECT_EQ(b0, hash_map.addBlock(0, 1));

  matrix->takePatternFromHash(hash_map);
  EXPECT_EQ(b0, matrix->block(0, 1));
  EXPECT_EQ(b1, matrix->block(1, 1));
  EXPECT_EQ(2, matrix->nonZeroBlocks());
  EXPECT_TRUE(hash_map.blockCols()[1].empty());
}
