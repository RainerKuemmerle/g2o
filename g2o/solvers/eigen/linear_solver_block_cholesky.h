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

#ifndef G2O_LINEAR_SOLVER_BLOCK_CHOLESKY_H
#define G2O_LINEAR_SOLVER_BLOCK_CHOLESKY_H

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <functional>
#include <vector>

#include "Eigen/Core"

#include "g2o/core/batch_stats.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/linear_solver.h"
#include "g2o/core/marginal_covariance_cholesky.h"
#include "g2o/core/matrix_structure.h"
#include "g2o/solvers/eigen/block_cholesky_kernels.h"
#include "g2o/solvers/eigen/eigen_amd.h"
#include "g2o/stuff/logger.h"
#include "g2o/stuff/timeutil.h"

namespace g2o {

/**
 * \brief linear solver using a sparse Cholesky decomposition on fixed-size
 * blocks
 *
 * An up-looking Cholesky decomposition whose entries are the blocks of the
 * matrix, i.e., the factor L is stored as a sparse matrix of PxP blocks, where
 * P is the size of MatrixType. All blocks of the matrix need to have this size.
 * Matrices with blocks of different sizes need another solver.
 *
 * The fill-in reducing ordering (AMD) is always computed on the blocks, the
 * setting of blockOrdering() has no effect.
 *
 * Has no dependencies except Eigen.
 */
template <typename MatrixType>
class LinearSolverBlockCholesky : public LinearSolverCCS<MatrixType> {
  static_assert(
      MatrixType::RowsAtCompileTime != Eigen::Dynamic &&
          MatrixType::RowsAtCompileTime == MatrixType::ColsAtCompileTime,
      "LinearSolverBlockCholesky requires square blocks of fixed size");

 public:
  static constexpr int kBlockDim = MatrixType::RowsAtCompileTime;

  LinearSolverBlockCholesky() : LinearSolverCCS<MatrixType>() {}

  bool init() override {
    init_ = true;
    return true;
  }

  bool solve(const SparseBlockMatrix<MatrixType>& A, double* x,
             double* b) override {
    double t;
    if (!computeCholesky(A, t, b)) return false;

    solveBackward(x);
    G2OBatchStatistics* globalStats = G2OBatchStatistics::globalStats();
    if (globalStats) {
      globalStats->timeNumericDecomposition += get_monotonic_time() - t;
      globalStats->choleskyNNZ = scalarNonZeros();
    }
    // NaN in b is not detected by the decomposition
    return VectorX::ConstMapType(x, scalarIndex(size_)).allFinite();
  }

 protected:
  using Block = Eigen::Matrix<double, kBlockDim, kBlockDim>;
  using BlockVector = Eigen::Matrix<double, kBlockDim, 1>;

  bool init_ = true;
  int size_ = 0;  ///< number of block columns
#if defined(G2O_BLOCK_CHOLESKY_AVX2)
  //! use the AVX2 kernel for 6x6 blocks
  bool useAvx2_ = internal::cpuSupportsAvx2Fma();
#else
  bool useAvx2_ = false;
#endif

  /** symbolic decomposition, constant for a given pattern **/
  //! permutation_[i] is the position of block i after re-ordering
  std::vector<int> permutation_;
  // the upper triangle of the permuted matrix in compressed column form
  std::vector<int> columnPtr_;
  std::vector<int> rowIndex_;
  std::vector<int> source_;      ///< the block of A which provides the values
  std::vector<char> transpose_;  ///< whether the block of A is transposed
  // the pattern of the factor L
  std::vector<int> factorColumnPtr_;
  std::vector<int> factorRowIndex_;  ///< sorted, diagonal block comes first
  // the columns of each row of L (w/o diagonal) in the order of processing
  std::vector<int> rowPtr_;
  std::vector<int> rowColumns_;

  /** numeric decomposition **/
  std::vector<const MatrixType*> blocks_;  ///< the blocks of A
  std::vector<Block> factor_;              ///< the blocks of L
  //! reciprocals of the diagonal of L, per block column
  std::vector<BlockVector> inverseDiagonal_;
  std::vector<Block> work_;  ///< dense column of blocks, zero in between
  std::vector<int> columnEnd_;
  std::vector<BlockVector> y_;  ///< permuted right hand side / solution

  /**
   * Compute the decomposition, t is set to the start of the numeric part. A
   * right hand side b is forward substituted along the way, see factorize().
   */
  bool computeCholesky(const SparseBlockMatrix<MatrixType>& A, double& t,
                       const double* b = nullptr) {
    // the symbolic decomposition is only required once after init()
    if (init_ && !computeSymbolicDecomposition(A)) return false;
    init_ = false;

    t = get_monotonic_time();
    if (!factorize(A, b)) {  // the matrix is not positive definite
      if (this->writeDebug()) {
        G2O_ERROR(
            "Cholesky failure, writing debug.txt (Hessian loadable by Octave)");
        A.writeOctave("debug.txt");
      } else {
        G2O_DEBUG("Cholesky failure");
      }
      return false;
    }
    return true;
  }

  bool computeSymbolicDecomposition(const SparseBlockMatrix<MatrixType>& A) {
    const double t = get_monotonic_time();
    assert(A.rows() == A.cols() && "Matrix A is not square");
    size_ = static_cast<int>(A.blockCols().size());
    for (int i = 0; i < size_; ++i) {
      if (A.rowsOfBlock(i) != kBlockDim || A.colsOfBlock(i) != kBlockDim) {
        G2O_ERROR("Block {} of the matrix does not have the size {}", i,
                  kBlockDim);
        return false;
      }
    }

    if (!computeOrdering(A)) return false;
    const std::vector<int> parent = permuteStructure(A);
    computeFactorStructure(parent);

    work_.assign(size_, Block::Zero());
    y_.resize(size_);
    inverseDiagonal_.resize(size_);
    columnEnd_.resize(size_);
    factor_.resize(factorColumnPtr_[size_]);

    G2OBatchStatistics* globalStats = G2OBatchStatistics::globalStats();
    if (globalStats)
      globalStats->timeSymbolicDecomposition += get_monotonic_time() - t;
    return true;
  }

  //! fill-in reducing ordering of the blocks by AMD
  bool computeOrdering(const SparseBlockMatrix<MatrixType>& A) {
    permutation_.resize(size_);
    if (size_ == 0) return true;
    MatrixStructure structure;
    VectorXI ordering;
    if (!this->computeBlockOrdering(A, structure, eigenAmd, ordering))
      return false;
    for (int i = 0; i < size_; ++i) permutation_[ordering(i)] = i;
    return true;
  }

  /**
   * Apply the ordering to the pattern of A.
   * @returns the elimination tree of the permuted matrix, -1 marks a root
   */
  std::vector<int> permuteStructure(const SparseBlockMatrix<MatrixType>& A) {
    // count the entries per column of the permuted matrix
    columnPtr_.assign(size_ + 1, 0);
    for (int c = 0; c < size_; ++c) {
      for (const auto& rowBlock : A.blockCols()[c]) {
        const int r = rowBlock.first;
        if (r > c) break;  // only the upper triangle is used
        ++columnPtr_[std::max(permutation_[r], permutation_[c]) + 1];
      }
    }
    for (int c = 0; c < size_; ++c) columnPtr_[c + 1] += columnPtr_[c];

    const int numBlocks = columnPtr_[size_];
    rowIndex_.resize(numBlocks);
    source_.resize(numBlocks);
    transpose_.resize(numBlocks);
    blocks_.resize(numBlocks);
    std::vector<int> next(columnPtr_.begin(), columnPtr_.end() - 1);
    int source = 0;
    for (int c = 0; c < size_; ++c) {
      for (const auto& rowBlock : A.blockCols()[c]) {
        const int r = rowBlock.first;
        if (r > c) break;
        const int row = permutation_[r];
        const int col = permutation_[c];
        const int q = next[std::max(row, col)]++;
        rowIndex_[q] = std::min(row, col);
        source_[q] = source++;
        // For the diagonal, the lower triangle used by the decomposition has to
        // be taken from the upper triangle of A.
        transpose_[q] = row >= col ? 1 : 0;
      }
    }

    // elimination tree, using path compression on the ancestors
    std::vector<int> parent(size_, -1);
    std::vector<int> ancestor(size_, -1);
    for (int k = 0; k < size_; ++k) {
      for (int p = columnPtr_[k]; p < columnPtr_[k + 1]; ++p) {
        int i = rowIndex_[p];
        while (i != -1 && i < k) {
          const int next_i = ancestor[i];
          ancestor[i] = k;
          if (next_i == -1) parent[i] = k;
          i = next_i;
        }
      }
    }
    return parent;
  }

  //! the pattern of the rows and columns of the factor
  void computeFactorStructure(const std::vector<int>& parent) {
    // The pattern of row k of L are the nodes of the elimination tree which are
    // on the paths from the entries of column k of the matrix to node k.
    std::vector<int> mark(size_, -1);
    std::vector<int> path(size_);
    std::vector<int> stack(size_);
    std::vector<int> columnCount(size_, 1);  // the diagonal block
    rowPtr_.assign(1, 0);
    rowColumns_.clear();
    for (int k = 0; k < size_; ++k) {
      mark[k] = k;
      int top = size_;
      for (int p = columnPtr_[k]; p < columnPtr_[k + 1]; ++p) {
        int length = 0;
        for (int i = rowIndex_[p]; mark[i] != k; i = parent[i]) {
          path[length++] = i;
          mark[i] = k;
        }
        // results in a topological order
        while (length > 0) stack[--top] = path[--length];
      }
      for (int t = top; t < size_; ++t) ++columnCount[stack[t]];
      rowColumns_.insert(rowColumns_.end(), stack.begin() + top, stack.end());
      rowPtr_.push_back(static_cast<int>(rowColumns_.size()));
    }

    factorColumnPtr_.assign(size_ + 1, 0);
    for (int c = 0; c < size_; ++c)
      factorColumnPtr_[c + 1] = factorColumnPtr_[c] + columnCount[c];

    // visiting the rows in ascending order results in sorted columns
    factorRowIndex_.resize(factorColumnPtr_[size_]);
    std::vector<int> next(factorColumnPtr_.begin(), factorColumnPtr_.end() - 1);
    for (int k = 0; k < size_; ++k) {
      for (int t = rowPtr_[k]; t < rowPtr_[k + 1]; ++t)
        factorRowIndex_[next[rowColumns_[t]]++] = k;
      factorRowIndex_[next[k]++] = k;
    }
  }

  /** kernels on single blocks, L is lower triangular **/
  //! c -= a x^T
  static void subtractProduct(const Block& a, const Block& x, Block& c) {
    if constexpr (kBlockDim == 3) {
      // Eigen's product is slow for these small blocks. Compute the rows 0 and
      // 1 with packets and row 2 on its own. The product is computed before c,
      // which may miss the cache, is read.
      Eigen::Vector2d top[3];
      for (int j = 0; j < 3; ++j)
        top[j] = a.col(0).template head<2>() * x(j, 0) +
                 a.col(1).template head<2>() * x(j, 1) +
                 a.col(2).template head<2>() * x(j, 2);
      const Eigen::RowVector3d bottom = a.row(2) * x.transpose();
      for (int j = 0; j < 3; ++j) c.col(j).template head<2>() -= top[j];
      c.row(2) -= bottom;
    } else {
      c.noalias() -= a * x.transpose();
    }
  }

  //! work[rows[p]] -= factor[p] x^T for p in [0, n)
  void subtractProducts(const Block* factor, const int* rows, int n,
                        const Block& x, Block* work) const {
#if defined(G2O_BLOCK_CHOLESKY_AVX2)
    if constexpr (kBlockDim == 6) {
      static_assert(sizeof(Block) == 36 * sizeof(double));
      if (useAvx2_ && n > 0) {
        internal::subtractProducts6x6Avx2(factor->data(), rows, n, x.data(),
                                          work->data());
        return;
      }
    }
#endif
    for (int p = 0; p < n; ++p) subtractProduct(factor[p], x, work[rows[p]]);
  }

  /**
   * Solve X L^T = B^T for X. The substitution proceeds column by column of X,
   * such that it is vectorized over the rows.
   */
  static void solveOffDiagonal(const Block& l,
                               const BlockVector& inverseDiagonal,
                               const Block& b, Block& x) {
    for (int c = 0; c < kBlockDim; ++c) {
      BlockVector column = b.row(c).transpose();
      for (int d = 0; d < c; ++d) column -= x.col(d) * l(c, d);
      x.col(c) = column * inverseDiagonal(c);
    }
  }

  //! a -= x x^T, only the lower triangle of a is updated
  static void subtractOuterProduct(Block& a, const Block& x) {
    for (int c = 0; c < kBlockDim; ++c)
      for (int r = c; r < kBlockDim; ++r) a(r, c) -= x.row(r).dot(x.row(c));
  }

  /**
   * Cholesky decomposition L L^T = A, only the lower triangle of A is read.
   * @returns false if A is not positive definite or contains NaN
   */
  static bool decomposeDiagonal(const Block& a, Block& l,
                                BlockVector& inverseDiagonal) {
    l.setZero();
    for (int c = 0; c < kBlockDim; ++c) {
      double pivot = a(c, c);
      for (int d = 0; d < c; ++d) pivot -= l(c, d) * l(c, d);
      if (!(pivot > 0.)) return false;  // also detects NaN
      l(c, c) = std::sqrt(pivot);
      inverseDiagonal(c) = 1. / l(c, c);
      for (int r = c + 1; r < kBlockDim; ++r) {
        double value = a(r, c);
        for (int d = 0; d < c; ++d) value -= l(r, d) * l(c, d);
        l(r, c) = value * inverseDiagonal(c);
      }
    }
    return true;
  }

  //! forward substitution, solve L y = y
  static void solveLower(const Block& l, const BlockVector& inverseDiagonal,
                         BlockVector& y) {
    for (int r = 0; r < kBlockDim; ++r) {
      for (int c = 0; c < r; ++c) y(r) -= l(r, c) * y(c);
      y(r) *= inverseDiagonal(r);
    }
  }

  //! backward substitution, solve L^T y = y
  static void solveLowerTransposed(const Block& l,
                                   const BlockVector& inverseDiagonal,
                                   BlockVector& y) {
    for (int r = kBlockDim - 1; r >= 0; --r) {
      for (int c = r + 1; c < kBlockDim; ++c) y(r) -= l(c, r) * y(c);
      y(r) *= inverseDiagonal(r);
    }
  }

  /**
   * Numeric decomposition, computes one row of L after the other. If b is not
   * nullptr, y_ is the solution of L y = P b afterwards, where P is the
   * ordering.
   */
  bool factorize(const SparseBlockMatrix<MatrixType>& A, const double* b) {
    assert(static_cast<int>(A.blockCols().size()) == size_ &&
           "Matrix changed without calling init()");
    size_t numBlocks = 0;
    for (int c = 0; c < size_; ++c) {
      for (const auto& rowBlock : A.blockCols()[c]) {
        if (rowBlock.first > c) break;
        assert(numBlocks < blocks_.size() &&
               "Pattern changed without calling init()");
        blocks_[numBlocks++] = rowBlock.second.get();
      }
    }
    assert(numBlocks == blocks_.size() &&
           "Pattern changed without calling init()");

    std::copy(factorColumnPtr_.begin(), factorColumnPtr_.end() - 1,
              columnEnd_.begin());
    if (b) {
      for (int i = 0; i < size_; ++i)
        y_[permutation_[i]] = Eigen::Map<const BlockVector>(b + scalarIndex(i));
    }
    for (int k = 0; k < size_; ++k) {
      for (int p = columnPtr_[k]; p < columnPtr_[k + 1]; ++p) {
        const MatrixType& block = *blocks_[source_[p]];
        if (transpose_[p])
          work_[rowIndex_[p]] = block.transpose();
        else
          work_[rowIndex_[p]] = block;
      }
      Block diagonal = work_[k];
      work_[k].setZero();

      // every entry of work_ which is written below is part of the row pattern
      // and hence reset to zero before the diagonal block is decomposed
      for (int t = rowPtr_[k]; t < rowPtr_[k + 1]; ++t) {
        const int i = rowColumns_[t];
        const int begin = factorColumnPtr_[i];
        Block& lki = factor_[columnEnd_[i]];  // the block in row k, column i
        solveOffDiagonal(factor_[begin], inverseDiagonal_[i], work_[i], lki);
        work_[i].setZero();
        // update the rows between i and k, computed by the previous rows
        subtractProducts(factor_.data() + begin + 1,
                         factorRowIndex_.data() + begin + 1,
                         columnEnd_[i] - begin - 1, lki, work_.data());
        subtractOuterProduct(diagonal, lki);
        if (b) y_[k].noalias() -= lki * y_[i];
        ++columnEnd_[i];
      }

      Block& lkk = factor_[columnEnd_[k]++];
      if (!decomposeDiagonal(diagonal, lkk, inverseDiagonal_[k])) return false;
      if (b) solveLower(lkk, inverseDiagonal_[k], y_[k]);
    }
    return true;
  }

  //! the first scalar index of a block
  static std::ptrdiff_t scalarIndex(int block) {
    return static_cast<std::ptrdiff_t>(block) * kBlockDim;
  }

  //! solve L^T P x = y_ for x
  void solveBackward(double* x) {
    for (int j = size_ - 1; j >= 0; --j) {
      const int begin = factorColumnPtr_[j];
      for (int p = begin + 1; p < factorColumnPtr_[j + 1]; ++p)
        y_[j].noalias() -= factor_[p].transpose() * y_[factorRowIndex_[p]];
      solveLowerTransposed(factor_[begin], inverseDiagonal_[j], y_[j]);
    }
    for (int i = 0; i < size_; ++i)
      Eigen::Map<BlockVector>(x + scalarIndex(i)) = y_[permutation_[i]];
  }

  //! number of non-zero elements in the scalar lower triangular factor
  [[nodiscard]] size_t scalarNonZeros() const {
    const size_t diagonalElements = kBlockDim * (kBlockDim + 1) / 2;
    const size_t offDiagonalBlocks = rowColumns_.size();
    return (size_ * diagonalElements) +
           (offDiagonalBlocks * kBlockDim * kBlockDim);
  }

  /**
   * Implementation of the general parts for computing the inverse blocks of the
   * linear system matrix. Here we call a function to do the underlying
   * computation.
   */
  bool solveBlocks_impl(const SparseBlockMatrix<MatrixType>& A,
                        const std::function<void(MarginalCovarianceCholesky&)>&
                            compute) override {
    double t;
    if (!computeCholesky(A, t)) return false;

    // expand the factor of blocks into a scalar matrix in CCS format
    const int n = size_ * kBlockDim;
    const size_t nonZeros = scalarNonZeros();
    std::vector<int> columnPtr;
    std::vector<int> rowIndex;
    std::vector<double> values;
    columnPtr.reserve(n + 1);
    rowIndex.reserve(nonZeros);
    values.reserve(nonZeros);
    for (int j = 0; j < size_; ++j) {
      for (int c = 0; c < kBlockDim; ++c) {
        columnPtr.push_back(static_cast<int>(rowIndex.size()));
        for (int p = factorColumnPtr_[j]; p < factorColumnPtr_[j + 1]; ++p) {
          const int blockRow = factorRowIndex_[p];
          // only the lower triangle of the diagonal block
          for (int r = blockRow == j ? c : 0; r < kBlockDim; ++r) {
            rowIndex.push_back((blockRow * kBlockDim) + r);
            values.push_back(factor_[p](r, c));
          }
        }
      }
    }
    columnPtr.push_back(static_cast<int>(rowIndex.size()));
    assert(rowIndex.size() == nonZeros);

    // scalar permutation, maps the index in A to the index in the factor
    std::vector<int> permutation(n);
    for (int i = 0; i < n; ++i)
      permutation[i] =
          (permutation_[i / kBlockDim] * kBlockDim) + (i % kBlockDim);

    MarginalCovarianceCholesky mcc;
    mcc.setCholeskyFactor(n, columnPtr.data(), rowIndex.data(), values.data(),
                          permutation.data());
    compute(mcc);  // call the desired computation on the mcc object

    G2OBatchStatistics* globalStats = G2OBatchStatistics::globalStats();
    if (globalStats) globalStats->choleskyNNZ = nonZeros;
    return true;
  }
};

}  // namespace g2o

#endif
