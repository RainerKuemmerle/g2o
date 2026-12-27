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

#ifndef G2O_LINEAR_SOLVER_H
#define G2O_LINEAR_SOLVER_H

#include <cassert>
#include <functional>
#include <vector>

#include "g2o/core/block_ordering.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/marginal_covariance_cholesky.h"
#include "g2o/core/matrix_structure.h"
#include "g2o/core/sparse_block_matrix.h"
#include "g2o/core/sparse_block_matrix_ccs.h"

namespace g2o {

/**
 * \brief basic solver for Ax = b
 *
 * basic solver for Ax = b which has to reimplemented for different linear
 * algebra libraries. A is assumed to be symmetric (only upper triangular block
 * is stored) and positive-semi-definite.
 */
template <typename MatrixType>
class LinearSolver {
 public:
  LinearSolver() = default;
  virtual ~LinearSolver() = default;

  /**
   * init for operating on matrices with a different non-zero pattern like
   * before
   */
  virtual bool init() = 0;

  /**
   * Assumes that A is the same matrix for several calls.
   * Among other assumptions, the non-zero pattern does not change!
   * If the matrix changes call init() before.
   * solve system Ax = b, x and b have to allocated beforehand!!
   */
  virtual bool solve(const SparseBlockMatrix<MatrixType>& A, double* x,
                     double* b) = 0;

  /**
   * Inverts the diagonal blocks of A
   * @returns false if not defined.
   */
  virtual bool solveBlocks(double**& blocks,
                           const SparseBlockMatrix<MatrixType>& A) {
    (void)blocks;
    (void)A;
    return false;
  }

  /**
   * Inverts the a block pattern of A in spinv
   * @returns false if not defined.
   */
  virtual bool solvePattern(
      SparseBlockMatrix<MatrixX>& spinv,
      const std::vector<std::pair<int, int>>& blockIndices,
      const SparseBlockMatrix<MatrixType>& A) {
    (void)spinv;
    (void)blockIndices;
    (void)A;
    return false;
  }

  //! write a debug dump of the system matrix if it is not PSD in solve
  [[nodiscard]] bool writeDebug() const { return writeDebug_; }
  void setWriteDebug(bool b) { writeDebug_ = b; }

  //! allocate block memory structure
  static void allocateBlocks(const SparseBlockMatrix<MatrixType>& A,
                             double**& blocks) {
    blocks = new double*[A.rows()];
    double** block = blocks;
    for (size_t i = 0; i < A.rowBlockIndices().size(); ++i) {
      int dim = A.rowsOfBlock(i) * A.colsOfBlock(i);
      *block = new double[dim];
      block++;
    }
  }

  //! de-allocate the block structure
  static void deallocateBlocks(const SparseBlockMatrix<MatrixType>& A,
                               double**& blocks) {
    for (size_t i = 0; i < A.rowBlockIndices().size(); ++i) {
      delete[] blocks[i];
    }
    delete[] blocks;
    blocks = nullptr;
  }

  /**
   * Compute a fill-in reducing ordering of the blocks.
   * @param A the matrix, only the upper triangle is considered
   * @param structure is set to the block structure of A
   * @param orderingFunction computes a single ordering, e.g., by AMD
   * @param ordering the block placed at each position (output)
   */
  static bool computeBlockOrdering(const SparseBlockMatrix<MatrixType>& A,
                                   MatrixStructure& structure,
                                   const OrderingFunction& orderingFunction,
                                   VectorXI& ordering) {
    A.fillBlockStructure(structure);
    std::vector<int> blockSizes(A.blockCols().size());
    for (size_t i = 0; i < blockSizes.size(); ++i)
      blockSizes[i] = A.colsOfBlock(i);
    return computeBestOrdering(structure, blockSizes, orderingFunction,
                               ordering);
  }

  /**
   * Convert a block permutation matrix to a scalar permutation
   */
  template <typename BlockDerived, typename ScalarDerived>
  static void blockToScalarPermutation(
      const SparseBlockMatrix<MatrixType>& A,
      const Eigen::MatrixBase<BlockDerived>& p,
      const Eigen::MatrixBase<ScalarDerived>& scalar /* output */) {
    int n = A.cols();
    auto& scalarPermutation =
        const_cast<Eigen::MatrixBase<ScalarDerived>&>(scalar);
    if (scalarPermutation.size() == 0) scalarPermutation.derived().resize(n);
    if (scalarPermutation.size() < n) scalarPermutation.derived().resize(2 * n);
    size_t scalarIdx = 0;
    for (size_t i = 0; i < A.colBlockIndices().size(); ++i) {
      int base = A.colBaseOfBlock(p(i));
      int nCols = A.colsOfBlock(p(i));
      for (int j = 0; j < nCols; ++j) {
        scalarPermutation(scalarIdx++) = base++;
      }
    }
    assert((int)scalarIdx == n);
  }

 protected:
  bool writeDebug_ = false;
};

/**
 * \brief Solver with faster iterating structure for the linear matrix
 */
template <typename MatrixType>
class LinearSolverCCS : public LinearSolver<MatrixType> {
 public:
  LinearSolverCCS() : LinearSolver<MatrixType>(), ccsMatrix_(nullptr) {}
  ~LinearSolverCCS() override = default;

  bool solveBlocks(double**& blocks,
                   const SparseBlockMatrix<MatrixType>& A) override {
    auto compute = [&](MarginalCovarianceCholesky& mcc) {
      if (!blocks) LinearSolverCCS<MatrixType>::allocateBlocks(A, blocks);
      mcc.computeCovariance(blocks, A.rowBlockIndices());
    };
    return solveBlocks_impl(A, compute);
  }

  bool solvePattern(SparseBlockMatrix<MatrixX>& spinv,
                    const std::vector<std::pair<int, int>>& blockIndices,
                    const SparseBlockMatrix<MatrixType>& A) override {
    auto compute = [&](MarginalCovarianceCholesky& mcc) {
      mcc.computeCovariance(spinv, A.rowBlockIndices(), blockIndices);
    };
    return solveBlocks_impl(A, compute);
  }

  //! do the AMD ordering on the blocks or on the scalar matrix
  [[nodiscard]] bool blockOrdering() const { return blockOrdering_; }
  void setBlockOrdering(bool blockOrdering) { blockOrdering_ = blockOrdering; }

 protected:
  std::unique_ptr<SparseBlockMatrixCCS<MatrixType>> ccsMatrix_;
  bool blockOrdering_{true};

  void initMatrixStructure(const SparseBlockMatrix<MatrixType>& A) {
    ccsMatrix_ = std::make_unique<SparseBlockMatrixCCS<MatrixType>>(
        A.rowBlockIndices(), A.colBlockIndices());
    A.fillSparseBlockMatrixCCS(*ccsMatrix_);
  }

  virtual bool solveBlocks_impl(
      const SparseBlockMatrix<MatrixType>& A,
      const std::function<void(MarginalCovarianceCholesky&)>& compute) = 0;
};

}  // namespace g2o

#endif
