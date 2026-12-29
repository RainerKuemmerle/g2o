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

#ifndef G2O_LINEAR_SOLVER_PCG_H
#define G2O_LINEAR_SOLVER_PCG_H

#include <cassert>
#include <cmath>
#include <cstddef>
#include <functional>
#include <utility>
#include <vector>

#include "Eigen/Core"

#include "g2o/core/batch_stats.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/linear_solver.h"
#include "g2o/core/sparse_block_matrix.h"
#include "g2o/stuff/logger.h"
#include "g2o/stuff/misc.h"

namespace g2o {

/**
 * \brief linear solver using PCG, pre-conditioner is block Jacobi
 */
template <typename MatrixType>
class LinearSolverPCG : public LinearSolver<MatrixType> {
 public:
  LinearSolverPCG() : LinearSolver<MatrixType>() {}

  bool init() override {
    residual_ = -1.0;
    indices_.clear();
    sparseMat_.clear();
    return true;
  }

  bool solve(const SparseBlockMatrix<MatrixType>& A, double* x,
             double* b) override;

  //! return the tolerance for terminating PCG before convergence
  [[nodiscard]] double tolerance() const { return tolerance_; }
  void setTolerance(double tolerance) { tolerance_ = tolerance; }

  [[nodiscard]] int maxIterations() const { return maxIter_; }
  void setMaxIterations(int maxIter) { maxIter_ = maxIter; }

  [[nodiscard]] bool absoluteTolerance() const { return absoluteTolerance_; }
  void setAbsoluteTolerance(bool absoluteTolerance) {
    absoluteTolerance_ = absoluteTolerance;
  }

  [[nodiscard]] bool verbose() const { return verbose_; }
  void setVerbose(bool verbose) { verbose_ = verbose; }

 protected:
  using MatrixVector = std::vector<MatrixType>;
  using MatrixPtrVector = std::vector<std::reference_wrapper<const MatrixType>>;

  double tolerance_ = cst(1e-6);
  double residual_ = -1.;
  bool absoluteTolerance_ = true;
  bool verbose_ = false;
  int maxIter_ = -1;

  MatrixPtrVector diag_;
  MatrixVector J_;

  std::vector<std::pair<int, int>> indices_;
  MatrixPtrVector sparseMat_;

  template <typename T>
  void multDiag(const std::vector<int>& colBlockIndices, std::vector<T>& A,
                const VectorX& src, VectorX& dest);
  void mult(const std::vector<int>& colBlockIndices, const VectorX& src,
            VectorX& dest);
};

namespace internal {

#ifdef _MSC_VER
// MSVC does not like the template specialization, seems like MSVC applies type
// conversion which results in calling a fixed size method (segment<int>) on the
// dynamically sized matrices
template <typename MatrixType>
void pcg_axy(const MatrixType& A, const VectorX& x, int xoff, VectorX& y,
             int yoff) {
  y.segment(yoff, A.rows()) = A * x.segment(xoff, A.cols());
}
#else
template <typename MatrixType>
inline void pcg_axy(const MatrixType& A, const VectorX& x, int xoff, VectorX& y,
                    int yoff) {
  y.segment<MatrixType::RowsAtCompileTime>(yoff) =
      A * x.segment<MatrixType::ColsAtCompileTime>(xoff);
}

template <>
inline void pcg_axy(const MatrixX& A, const VectorX& x, int xoff, VectorX& y,
                    int yoff) {
  y.segment(yoff, A.rows()) = A * x.segment(xoff, A.cols());
}
#endif

template <typename MatrixType>
inline void pcg_axpy(const MatrixType& A, const VectorX& x, int xoff,
                     VectorX& y, int yoff) {
  y.segment<MatrixType::RowsAtCompileTime>(yoff) +=
      A * x.segment<MatrixType::ColsAtCompileTime>(xoff);
}

template <>
inline void pcg_axpy(const MatrixX& A, const VectorX& x, int xoff, VectorX& y,
                     int yoff) {
  y.segment(yoff, A.rows()) += A * x.segment(xoff, A.cols());
}

template <typename MatrixType>
inline void pcg_atxpy(const MatrixType& A, const VectorX& x, int xoff,
                      VectorX& y, int yoff) {
  y.segment<MatrixType::ColsAtCompileTime>(yoff) +=
      A.transpose() * x.segment<MatrixType::RowsAtCompileTime>(xoff);
}

template <>
inline void pcg_atxpy(const MatrixX& A, const VectorX& x, int xoff, VectorX& y,
                      int yoff) {
  y.segment(yoff, A.cols()) += A.transpose() * x.segment(xoff, A.rows());
}
}  // namespace internal
// helpers end

template <typename MatrixType>
bool LinearSolverPCG<MatrixType>::solve(const SparseBlockMatrix<MatrixType>& A,
                                        double* x, double* b) {  // NOLINT
  const bool indexRequired = indices_.empty();
  diag_.clear();
  J_.clear();

  // put the block matrix once in a linear structure, makes mult faster
  int colIdx = 0;
  for (size_t i = 0; i < A.blockCols().size(); ++i) {
    const typename SparseBlockMatrix<MatrixType>::IntBlockMap& col =
        A.blockCols()[i];
    for (const auto& elem : col) {
      // only the upper triangular block is needed
      if (elem.first == static_cast<int>(i)) {
        diag_.push_back(std::cref(*elem.second));
        J_.push_back(elem.second->inverse());
        break;
      }
      if (indexRequired) {
        indices_.emplace_back(
            elem.first > 0 ? A.rowBlockIndices()[elem.first - 1] : 0, colIdx);
        sparseMat_.push_back(std::cref(*elem.second));
      }
    }
    colIdx = A.colBlockIndices()[i];
  }

  const int n = A.rows();
  assert(n > 0 && "Hessian has 0 rows/cols");
  VectorX::MapType xvec(x, A.cols());
  xvec.setZero();

  VectorX r = VectorX::ConstMapType(b, n);
  VectorX d = VectorX::Zero(n);
  VectorX q = VectorX::Zero(n);
  VectorX s = VectorX::Zero(n);

  multDiag(A.colBlockIndices(), J_, r, d);
  double dn = r.dot(d);
  // dn is negative or NaN, if A is not positive definite or contains NaN
  bool ok = std::isfinite(dn) && dn >= 0.;
  double d0 = tolerance_ * dn;

  if (absoluteTolerance_) {
    if (residual_ > 0.0 && residual_ > d0) d0 = residual_;
  }

  int maxIter = maxIter_ < 0 ? A.rows() : maxIter_;

  int iteration;
  for (iteration = 0; ok && iteration < maxIter; ++iteration) {
    G2O_DEBUG("residual [{}]: {}", iteration, dn);
    if (dn <= d0) break;  // done
    mult(A.colBlockIndices(), d, q);
    const double curvature = d.dot(q);
    if (!(curvature > 0.)) {  // not positive definite, or NaN
      ok = false;
      break;
    }
    const double a = dn / curvature;
    xvec.noalias() += a * d;
    // TODO(goki): reset residual here every 50 iterations
    r.noalias() -= a * q;
    multDiag(A.colBlockIndices(), J_, r, s);
    const double dold = dn;
    dn = r.dot(s);
    const double ba = dn / dold;
    d = s + ba * d;
    ok = std::isfinite(dn) && dn >= 0.;
  }
  ok = ok && xvec.allFinite();
  residual_ = ok ? 0.5 * dn : -1.;
  G2OBatchStatistics* globalStats = G2OBatchStatistics::globalStats();
  if (globalStats) {
    globalStats->iterationsLinearSolver += iteration;
  }

  return ok;
}

template <typename MatrixType>
template <typename T>
void LinearSolverPCG<MatrixType>::multDiag(
    const std::vector<int>& colBlockIndices, std::vector<T>& A,
    const VectorX& src, VectorX& dest) {
  int row = 0;
  for (size_t i = 0; i < A.size(); ++i) {
    const MatrixType& mat = A[i];
    internal::pcg_axy(mat, src, row, dest, row);
    row = colBlockIndices[i];
  }
}

template <typename MatrixType>
void LinearSolverPCG<MatrixType>::mult(const std::vector<int>& colBlockIndices,
                                       const VectorX& src, VectorX& dest) {
  // first multiply with the diagonal
  multDiag(colBlockIndices, diag_, src, dest);

  // now multiply with the upper triangular block
  for (size_t i = 0; i < sparseMat_.size(); ++i) {
    const int& srcOffset = indices_[i].second;
    const int& destOffsetT = srcOffset;
    const int& destOffset = indices_[i].first;
    const int& srcOffsetT = destOffset;

    const MatrixType& a = sparseMat_[i];
    // destVec += *a * srcVec (according to the sub-vector parts)
    internal::pcg_axpy(a, src, srcOffset, dest, destOffset);
    // destVec += *a.transpose() * srcVec (according to the sub-vector parts)
    internal::pcg_atxpy(a, src, srcOffsetT, dest, destOffsetT);
  }
}

}  // namespace g2o

#endif
