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

// clang-format off
#include "g2o/config.h"
// clang-format on

#include <stdexcept>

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
#include "gtest/gtest.h"
#include "sparse_system_helper.h"

namespace {
struct BlockOrdering {
  template <typename T>
  void setOrdering(T& solver) {
    solver.setBlockOrdering(true);
  }
};

struct NoBlockOrdering {
  template <typename T>
  void setOrdering(T& solver) {
    solver.setBlockOrdering(false);
  }
};

struct NoopOrdering {
  template <typename T>
  void setOrdering(T& solver) {
    (void)solver;
  }
};

//! the type of the blocks of the matrix a linear solver works on
template <typename T>
struct SolverMatrixType;

template <template <typename> class Solver, typename MatrixType>
struct SolverMatrixType<Solver<MatrixType>> {
  using type = MatrixType;
};

/**
 * Copy the blocks of src into dest. Both have the same block structure, but the
 * type of the blocks may differ. All the blocks of the test matrix are 3x3, it
 * is therefore also suitable for a solver which requires blocks of fixed size.
 */
template <typename MatrixType>
void copyBlocks(const g2o::SparseBlockMatrixX& src,
                g2o::SparseBlockMatrix<MatrixType>& dest) {
  dest = g2o::SparseBlockMatrix<MatrixType>(
      src.rowBlockIndices().data(), src.colBlockIndices().data(),
      src.rowBlockIndices().size(), src.colBlockIndices().size());
  for (int c = 0; c < static_cast<int>(src.blockCols().size()); ++c)
    for (const auto& [r, block] : src.blockCols()[c]) {
      // assigning to a block of a different fixed size is undefined
      if ((MatrixType::RowsAtCompileTime != Eigen::Dynamic &&
           MatrixType::RowsAtCompileTime != block->rows()) ||
          (MatrixType::ColsAtCompileTime != Eigen::Dynamic &&
           MatrixType::ColsAtCompileTime != block->cols()))
        throw std::invalid_argument("Size of the block does not match");
      *dest.block(r, c, true) = *block;
    }
}
}  // namespace

/**
 * Type parameterized class for a fixture to setup a linear solver along with
 * some data of a linear system to be solved.
 */
template <typename T>
class LS : public testing::Test {
 public:
  using LinearSolverType = typename T::first_type;
  using OrderingType = typename T::second_type;
  using MatrixType = typename SolverMatrixType<LinearSolverType>::type;

  LS() : linearsolver_(std::make_unique<LinearSolverType>()) {
    g2o::SparseBlockMatrixX test_matrix;
    g2o::internal::fillTestMatrix(test_matrix);
    copyBlocks(test_matrix, sparse_matrix_);
  }

 protected:
  std::unique_ptr<LinearSolverType> linearsolver_;
  OrderingType ordering_;
  g2o::SparseBlockMatrix<MatrixType> sparse_matrix_;
  g2o::MatrixX matrix_inverse_ = g2o::internal::createTestMatrixInverse();
  g2o::VectorX x_vector_ = g2o::internal::createTestVectorX();
  g2o::VectorX b_vector_ = g2o::internal::createTestVectorB();
};
TYPED_TEST_SUITE_P(LS);

TYPED_TEST_P(LS, Solve) {
  this->ordering_.setOrdering(*this->linearsolver_);

  g2o::VectorX solver_solution;
  for (int solve_iter = 0; solve_iter < 2; ++solve_iter) {
    solver_solution.setZero(this->b_vector_.size());
    this->linearsolver_->solve(this->sparse_matrix_, solver_solution.data(),
                               this->b_vector_.data());

    ASSERT_TRUE(solver_solution.isApprox(this->x_vector_, 1e-6))
        << "Solution differs on iteration " << solve_iter;
  }
}

TYPED_TEST_P(LS, SolvePattern) {
  this->ordering_.setOrdering(*this->linearsolver_);

  g2o::SparseBlockMatrixX spinv;
  std::vector<std::pair<int, int>> blockIndices;
  blockIndices.reserve(
      static_cast<int>(this->sparse_matrix_.rowBlockIndices().size()));
  for (int i = 0;
       i < static_cast<int>(this->sparse_matrix_.rowBlockIndices().size()); ++i)
    blockIndices.emplace_back(i, i);

  bool state = this->linearsolver_->solvePattern(spinv, blockIndices,
                                                 this->sparse_matrix_);
  ASSERT_TRUE(!state || spinv.rowBlockIndices().size() == blockIndices.size());
  if (!state) {  // solver does not implement solving for a pattern return in
                 // this case
    std::cerr << "Solver does not support solvePattern()\n";
    SUCCEED();
    return;
  }

  for (const auto& idx : blockIndices) {
    int rr = spinv.rowBaseOfBlock(idx.first);
    int cc = spinv.colBaseOfBlock(idx.second);
    int numRows = spinv.rowsOfBlock(idx.first);
    int numCols = spinv.colsOfBlock(idx.second);

    g2o::MatrixX expected =
        this->matrix_inverse_.block(rr, cc, numRows, numCols);
    const g2o::MatrixX actual = *spinv.block(idx.first, idx.second);

    EXPECT_TRUE(actual.isApprox(expected, 1e-6))
        << "block " << idx.first << " " << idx.second << " differs";
  }
}

TYPED_TEST_P(LS, SolvePatternOffDiagonal) {
  this->ordering_.setOrdering(*this->linearsolver_);

  // Collect all pairs, also those not part of the pattern of the matrix
  const int num_blocks = this->sparse_matrix_.rowBlockIndices().size();
  std::vector<std::pair<int, int>> all_pairs;
  for (int r = 0; r < num_blocks; ++r)
    for (int c = 0; c < num_blocks; ++c) all_pairs.emplace_back(r, c);

  // request everything at once and each block individually
  std::vector<std::vector<std::pair<int, int>>> requests = {all_pairs};
  for (const auto& p : all_pairs) requests.push_back({p});

  for (const auto& block_indices : requests) {
    g2o::SparseBlockMatrixX spinv;
    if (!this->linearsolver_->solvePattern(spinv, block_indices,
                                           this->sparse_matrix_)) {
      GTEST_SKIP() << "Solver does not support solvePattern()";
    }
    ASSERT_EQ(block_indices.size(), spinv.nonZeroBlocks());
    for (const auto& [row, col] : block_indices) {
      const g2o::MatrixX expected = this->matrix_inverse_.block(
          spinv.rowBaseOfBlock(row), spinv.colBaseOfBlock(col),
          spinv.rowsOfBlock(row), spinv.colsOfBlock(col));
      EXPECT_LT((*spinv.block(row, col) - expected).norm(),
                1e-6 * this->matrix_inverse_.norm())
          << "block " << row << " " << col << " differs";
    }
  }
}

TYPED_TEST_P(LS, SolveBlocks) {
  this->ordering_.setOrdering(*this->linearsolver_);

  double** blocks = nullptr;
  bool state = this->linearsolver_->solveBlocks(blocks, this->sparse_matrix_);
  ASSERT_TRUE(!state || blocks != nullptr);
  if (!state) {  // solver does not implement solving for a pattern return in
                 // this case
    std::cerr << "Solver does not support solveBlocks()\n";
    SUCCEED();
    return;
  }

  for (size_t i = 0; i < this->sparse_matrix_.rowBlockIndices().size(); ++i) {
    int rr = this->sparse_matrix_.rowBaseOfBlock(i);
    int cc = this->sparse_matrix_.colBaseOfBlock(i);
    int numRows = this->sparse_matrix_.rowsOfBlock(i);
    int numCols = this->sparse_matrix_.colsOfBlock(i);

    g2o::MatrixX expected =
        this->matrix_inverse_.block(rr, cc, numRows, numCols);
    const g2o::MatrixX::MapType actual(blocks[i], numRows, numCols);

    EXPECT_TRUE(actual.isApprox(expected, 1e-6))
        << "block " << i << " " << i << " differs";
  }
  TypeParam::first_type::deallocateBlocks(this->sparse_matrix_, blocks);
}

TYPED_TEST_P(LS, FailForIndefiniteMatrix) {
  this->ordering_.setOrdering(*this->linearsolver_);

  g2o::VectorX solution = g2o::VectorX::Zero(this->b_vector_.size());
  ASSERT_TRUE(this->linearsolver_->solve(this->sparse_matrix_, solution.data(),
                                         this->b_vector_.data()));

  double& diagonal = (*this->sparse_matrix_.block(0, 0))(0, 0);
  const double valid_value = diagonal;
  diagonal = -100.;
  EXPECT_FALSE(this->linearsolver_->solve(this->sparse_matrix_, solution.data(),
                                          this->b_vector_.data()));

  // the solver is still usable afterwards
  diagonal = valid_value;
  EXPECT_TRUE(this->linearsolver_->solve(this->sparse_matrix_, solution.data(),
                                         this->b_vector_.data()));
  EXPECT_TRUE(solution.isApprox(this->x_vector_, 1e-6));
}

// registering the test suite and all the types to be tested
REGISTER_TYPED_TEST_SUITE_P(LS, Solve, SolvePattern, SolvePatternOffDiagonal,
                            SolveBlocks, FailForIndefiniteMatrix);

using LinearSolverTypes = ::testing::Types<
#ifdef G2O_HAVE_CSPARSE
    std::pair<g2o::LinearSolverCSparse<g2o::MatrixX>, NoBlockOrdering>,
    std::pair<g2o::LinearSolverCSparse<g2o::MatrixX>, BlockOrdering>,
#endif
#ifdef G2O_HAVE_CHOLMOD
    std::pair<g2o::LinearSolverCholmod<g2o::MatrixX>, NoBlockOrdering>,
    std::pair<g2o::LinearSolverCholmod<g2o::MatrixX>, BlockOrdering>,
#endif
    std::pair<g2o::LinearSolverEigen<g2o::MatrixX>, NoBlockOrdering>,
    std::pair<g2o::LinearSolverEigen<g2o::MatrixX>, BlockOrdering>,
    std::pair<g2o::LinearSolverBlockCholesky<g2o::Matrix3>, NoopOrdering>,
    std::pair<g2o::LinearSolverDense<g2o::MatrixX>, NoopOrdering>>;
INSTANTIATE_TYPED_TEST_SUITE_P(LinearSolver, LS, LinearSolverTypes, );

// A single test for PCG
TEST(LS, LinearSolverPCGSolve) {
  g2o::LinearSolverPCG<g2o::MatrixX> solver;

  // test data
  g2o::SparseBlockMatrixX sparse_matrix;
  g2o::internal::fillTestMatrix(sparse_matrix);
  g2o::VectorX x_vector = g2o::internal::createTestVectorX();
  g2o::VectorX b_vector = g2o::internal::createTestVectorB();

  g2o::VectorX solver_solution;
  for (int solve_iter = 0; solve_iter < 2; ++solve_iter) {
    solver.init();
    solver_solution.setZero(b_vector.size());
    solver.solve(sparse_matrix, solver_solution.data(), b_vector.data());

    EXPECT_TRUE(solver_solution.isApprox(x_vector, 1e-3))
        << "Solution differs on iteration " << solve_iter;
  }
}
