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

#include "g2o/core/marginal_covariance_cholesky.h"

#include <algorithm>
#include <cassert>
#include <cstddef>
#include <tuple>
#include <utility>
#include <vector>

#include "Eigen/Core"

#include "g2o/core/eigen_types.h"
#include "g2o/core/sparse_block_matrix.h"

namespace g2o {

void MarginalCovarianceCholesky::setCholeskyFactor(int n, int* Lp, int* Li,
                                                   double* Lx, int* permInv) {
  n_ = n;
  Ap_ = Lp;
  Ai_ = Li;
  Ax_ = Lx;
  perm_ = permInv;

  // pre-compute reciprocal values of the diagonal of L
  diag_.resize(n);
  for (int r = 0; r < n; ++r) {
    const int& sc = Ap_[r];  // L is lower triangular, thus the first elem in
                             // the column is the diagonal entry
    assert(r == Ai_[sc] && "Error in CCS storage of L");
    assert(std::is_sorted(Ai_ + sc, Ai_ + Ap_[r + 1]) &&
           "Row indices of L are not sorted");
    diag_[r] = 1.0 / Ax_[sc];
  }
}

int MarginalCovarianceCholesky::findInFactor(int r, int c) const {
  assert(r >= c);
  const int* begin = Ai_;
  const int* end = begin + Ap_[c + 1];
  const int* it = std::lower_bound(begin + Ap_[c], end, r);
  return it != end && *it == r ? static_cast<int>(it - begin) : -1;
}

void MarginalCovarianceCholesky::computeElements(
    std::vector<Element>& elements) const {
  if (elements.empty()) return;

  // Exploit the symmetry: r >= c, as in L
  for (auto& elem : elements) {
    if (elem.r < elem.c) std::swap(elem.r, elem.c);
  }
  std::sort(elements.begin(), elements.end(),
            [](const Element& a, const Element& b) {
              return std::tie(a.c, a.r) < std::tie(b.c, b.r);
            });

  auto columnSize = [this](int col) { return Ap_[col + 1] - Ap_[col]; };

  // The elements outside of the pattern can only be computed by solving
  const auto firstOutside = std::stable_partition(
      elements.begin(), elements.end(), [this](const Element& elem) {
        return findInFactor(elem.r, elem.c) >= 0;
      });
  std::vector<Element> outside(firstOutside, elements.end());
  elements.erase(firstOutside, elements.end());
  computeBySolving(outside);
  if (elements.empty()) return;

  // An element of the inverse in column c of the pattern depends on the columns
  // on the path from c to the root of the elimination tree.
  std::vector<char> required(n_, 0);
  double costPattern = 0;
  for (const auto& elem : elements) {
    for (int k = elem.c; k >= 0 && !required[k]; k = parent(k)) {
      required[k] = 1;
      for (int p = Ap_[k] + 1; p < Ap_[k + 1]; ++p)
        costPattern += columnSize(Ai_[p]);
    }
  }
  // Solving visits the path to the root twice for each of the columns
  std::vector<double> pathCost(n_, 0.);
  for (int k = n_ - 1; k >= 0; --k) {
    if (!required[k]) continue;
    const int next = parent(k);
    pathCost[k] = columnSize(k) + (next >= 0 ? pathCost[next] : 0.);
  }
  double costSolving = 0;
  int previousColumn = -1;
  for (const auto& elem : elements) {
    if (elem.c == previousColumn) continue;
    previousColumn = elem.c;
    costSolving += 2 * pathCost[elem.c];
  }

  if (costSolving < costPattern)
    computeBySolving(elements);
  else
    computeOnPattern(elements, required);
}

void MarginalCovarianceCholesky::computeOnPattern(
    const std::vector<Element>& elements,
    const std::vector<char>& requiredColumns) const {
  // the inverse, same storage as L
  std::vector<double> inverse(Ap_[n_]);
  std::vector<int> position(n_, -1);  // row -> index in the current column
  std::vector<double> sum;            // inverse * L for the current column

  for (int col = n_ - 1; col >= 0; --col) {
    if (!requiredColumns[col]) continue;
    const int begin = Ap_[col] + 1;  // skip the diagonal
    const int size = Ap_[col + 1] - begin;
    const int* rows = Ai_ + begin;
    const double* l = Ax_ + begin;

    for (int i = 0; i < size; ++i) position[rows[i]] = i;
    sum.assign(size, 0.);
    // The rows of this column are a subset of the rows in column rows[i],
    // hence all the elements we need have been computed already.
    for (int i = 0; i < size; ++i) {
      const int k = rows[i];
      sum[i] += inverse[Ap_[k]] * l[i];
      for (int p = Ap_[k] + 1; p < Ap_[k + 1]; ++p) {
        const int j = position[Ai_[p]];
        if (j < 0) continue;
        sum[j] += inverse[p] * l[i];
        sum[i] += inverse[p] * l[j];
      }
    }
    double diagSum = 0.;
    for (int i = 0; i < size; ++i) {
      const double value = -sum[i] * diag_[col];
      inverse[begin + i] = value;
      diagSum += value * l[i];
      position[rows[i]] = -1;
    }
    inverse[Ap_[col]] = diag_[col] * (diag_[col] - diagSum);
  }

  for (const auto& elem : elements)
    *elem.value = inverse[findInFactor(elem.r, elem.c)];
}

void MarginalCovarianceCholesky::computeBySolving(
    const std::vector<Element>& elements) const {
  if (elements.empty()) return;

  // Solve L L^T z = e_c. Only the elements on the path from c to the root are
  // non-zero for y = L^T z and to obtain z_r we need the path from r.
  std::vector<double> y(n_, 0.);
  std::vector<double> z(n_, 0.);
  std::vector<int> computedFor(n_, -1);  // column for which z is valid
  std::vector<int> path;

  for (auto it = elements.begin(); it != elements.end();) {
    const int col = it->c;

    y[col] = 1.;
    for (int k = col; k >= 0; k = parent(k)) {
      y[k] *= diag_[k];
      for (int p = Ap_[k] + 1; p < Ap_[k + 1]; ++p) y[Ai_[p]] -= Ax_[p] * y[k];
    }

    for (; it != elements.end() && it->c == col; ++it) {
      path.clear();
      for (int k = it->r; k >= 0 && computedFor[k] != col; k = parent(k))
        path.push_back(k);
      for (auto k = path.rbegin(); k != path.rend(); ++k) {
        double value = y[*k];
        for (int p = Ap_[*k] + 1; p < Ap_[*k + 1]; ++p)
          value -= Ax_[p] * z[Ai_[p]];
        z[*k] = value * diag_[*k];
        computedFor[*k] = col;
      }
      *it->value = z[it->r];
    }

    for (int k = col; k >= 0; k = parent(k)) y[k] = 0.;
  }
}

void MarginalCovarianceCholesky::computeCovariance(
    double** covBlocks, const std::vector<int>& blockIndices) {
  std::vector<Element> elements;
  int base = 0;
  for (size_t i = 0; i < blockIndices.size(); ++i) {
    const int vdim = blockIndices[i] - base;
    // the block is symmetric, compute the upper triangle
    for (int rr = 0; rr < vdim; ++rr)
      for (int cc = rr; cc < vdim; ++cc)
        elements.push_back({permuted(rr + base), permuted(cc + base),
                            &covBlocks[i][(rr * vdim) + cc]});
    base = blockIndices[i];
  }

  computeElements(elements);

  base = 0;
  for (size_t i = 0; i < blockIndices.size(); ++i) {
    const int vdim = blockIndices[i] - base;
    for (int rr = 0; rr < vdim; ++rr)
      for (int cc = rr + 1; cc < vdim; ++cc)
        covBlocks[i][(cc * vdim) + rr] = covBlocks[i][(rr * vdim) + cc];
    base = blockIndices[i];
  }
}

void MarginalCovarianceCholesky::computeCovariance(
    SparseBlockMatrix<MatrixX>& spinv, const std::vector<int>& rowBlockIndices,
    const std::vector<std::pair<int, int> >& blockIndices) {
  // allocate the sparse
  spinv = SparseBlockMatrix<MatrixX>(
      rowBlockIndices.data(), rowBlockIndices.data(), rowBlockIndices.size(),
      rowBlockIndices.size());
  std::vector<Element> elements;
  for (const auto& [blockRow, blockCol] : blockIndices) {
    assert(blockRow >= 0);
    assert(blockRow < static_cast<int>(rowBlockIndices.size()));
    assert(blockCol >= 0);
    assert(blockCol < static_cast<int>(rowBlockIndices.size()));

    const int rowBase = spinv.rowBaseOfBlock(blockRow);
    const int colBase = spinv.colBaseOfBlock(blockCol);

    MatrixX* block = spinv.block(blockRow, blockCol, true);
    assert(block);
    for (int iCol = 0; iCol < block->cols(); ++iCol)
      for (int iRow = 0; iRow < block->rows(); ++iRow)
        elements.push_back({permuted(rowBase + iRow), permuted(colBase + iCol),
                            &(*block)(iRow, iCol)});
  }

  computeElements(elements);
}

}  // namespace g2o
