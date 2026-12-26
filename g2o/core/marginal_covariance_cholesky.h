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

#ifndef G2O_MARGINAL_COVARIANCE_CHOLESKY_H
#define G2O_MARGINAL_COVARIANCE_CHOLESKY_H

#include <utility>
#include <vector>

#include "g2o/core/eigen_types.h"
#include "g2o/core/g2o_core_api.h"
#include "g2o/core/sparse_block_matrix.h"

namespace g2o {

/**
 * \brief computing the marginal covariance given a cholesky factor (lower
 * triangle of the factor)
 *
 * Only the requested elements of the inverse and the elements required to
 * compute them are evaluated. Depending on the estimated number of operations
 * either of the following is applied:
 * - Evaluate the inverse on the sparsity pattern of L (Takahashi et al. 1973)
 *   for the columns the requested elements depend on. Preferred, if a large
 *   part of the inverse is requested.
 * - Solve for the requested columns of the inverse, whereas only the
 *   path to the root of the elimination tree is visited. Preferred, if few
 *   elements are requested. Also covers elements which are not part of the
 *   pattern of L.
 */
class G2O_CORE_API MarginalCovarianceCholesky {
 public:
  MarginalCovarianceCholesky() = default;
  ~MarginalCovarianceCholesky() = default;

  /**
   * compute the marginal cov for the given block indices, write the result to
   * the covBlocks memory (which has to be provided by the caller).
   */
  void computeCovariance(double** covBlocks,
                         const std::vector<int>& blockIndices);

  /**
   * compute the marginal cov for the given block indices, write the result in
   * spinv).
   */
  void computeCovariance(SparseBlockMatrix<MatrixX>& spinv,
                         const std::vector<int>& rowBlockIndices,
                         const std::vector<std::pair<int, int> >& blockIndices);

  /**
   * set the CCS representation of the cholesky factor along with the inverse
   * permutation used to reduce the fill-in. permInv might be 0, will then not
   * permute the entries.
   *
   * The pointers provided by the user need to be still valid when calling
   * computeCovariance(). The pointers are owned by the caller,
   * MarginalCovarianceCholesky does not free the pointers.
   */
  void setCholeskyFactor(int n, int* Lp, int* Li, double* Lx, int* permInv);

 protected:
  //! an element of the covariance, indices after applying the permutation
  struct Element {
    int r;          ///< the row
    int c;          ///< the column
    double* value;  ///< where to store the result
  };

  // information about the cholesky factor (lower triangle)
  int n_{0};             ///< L is an n X n matrix
  int* Ap_{nullptr};     ///< column pointer of the CCS storage
  int* Ai_{nullptr};     ///< row indices of the CCS storage, sorted per column
  double* Ax_{nullptr};  ///< values of the cholesky factor
  int* perm_{nullptr};   ///< permutation of the cholesky factor. Variable
                         ///< re-ordering for better fill-in

  std::vector<double> diag_;  ///< cache 1 / L_ii to avoid recalculations

  //! apply the permutation
  [[nodiscard]] int permuted(int i) const { return perm_ ? perm_[i] : i; }
  //! parent in the elimination tree, -1 for a root
  [[nodiscard]] int parent(int col) const {
    return Ap_[col] + 1 < Ap_[col + 1] ? Ai_[Ap_[col] + 1] : -1;
  }
  //! position of an element with r >= c in the CCS storage, -1 if not contained
  [[nodiscard]] int findInFactor(int r, int c) const;

  //! compute all the elements, modifies the order of the elements
  void computeElements(std::vector<Element>& elements) const;
  //! compute elements by evaluating the inverse on the pattern of L
  void computeOnPattern(const std::vector<Element>& elements,
                        const std::vector<char>& requiredColumns) const;
  //! compute elements by solving, elements have to be sorted by column
  void computeBySolving(const std::vector<Element>& elements) const;
};

}  // namespace g2o

#endif
