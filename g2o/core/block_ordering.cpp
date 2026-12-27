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

#include "g2o/core/block_ordering.h"

#include <algorithm>
#include <cassert>
#include <numeric>
#include <random>
#include <utility>
#include <vector>

#include "g2o/core/eigen_types.h"
#include "g2o/core/matrix_structure.h"

namespace g2o {

namespace {
//! maximum number of orderings which are compared
constexpr int kMaxOrderings = 8;
/**
 * Computing and evaluating an ordering takes about as long as this number of
 * operations of the decomposition per non-zero block of the symmetric matrix.
 */
constexpr double kOperationsPerOrdering = 1000.;

//! the upper triangle after moving column i to position[i]
void permutePattern(const MatrixStructure& pattern,
                    const std::vector<int>& position, MatrixStructure& result) {
  const int n = pattern.n;
  result.alloc(n, pattern.Ap[n]);
  std::vector<int> next(n + 1, 0);
  for (int c = 0; c < n; ++c)
    for (int p = pattern.Ap[c]; p < pattern.Ap[c + 1]; ++p)
      ++next[std::max(position[pattern.Aii[p]], position[c]) + 1];
  std::partial_sum(next.begin(), next.end(), next.begin());
  std::copy(next.begin(), next.end(), result.Ap);
  for (int c = 0; c < n; ++c) {
    for (int p = pattern.Ap[c]; p < pattern.Ap[c + 1]; ++p) {
      const auto [row, col] =
          std::minmax({position[pattern.Aii[p]], position[c]});
      result.Aii[next[col]++] = row;
    }
  }
  for (int c = 0; c < n; ++c)
    std::sort(result.Aii + result.Ap[c], result.Aii + result.Ap[c + 1]);
}

}  // namespace

double choleskyOperations(const MatrixStructure& pattern,
                          const std::vector<int>& blockSizes,
                          const VectorXI& ordering) {
  const int n = pattern.n;
  std::vector<int> position(n);
  for (int k = 0; k < n; ++k) position[ordering(k)] = k;
  MatrixStructure permuted;
  permutePattern(pattern, position, permuted);

  // Traverse the elimination tree to obtain the pattern of each row
  std::vector<int> parent(n, -1);
  std::vector<int> mark(n, -1);
  std::vector<double> rowsBelow(n, 0.);  // scalar rows below the diagonal block
  for (int k = 0; k < n; ++k) {
    mark[k] = k;
    const int size = blockSizes[ordering(k)];
    for (int p = permuted.Ap[k]; p < permuted.Ap[k + 1]; ++p) {
      for (int i = permuted.Aii[p]; mark[i] != k; i = parent[i]) {
        if (parent[i] == -1) parent[i] = k;
        rowsBelow[i] += size;
        mark[i] = k;
      }
    }
  }

  double operations = 0.;
  for (int k = 0; k < n; ++k) {
    for (int size = blockSizes[ordering(k)]; size > 0; --size) {
      const double nonZeros = rowsBelow[k] + size;
      operations += nonZeros * nonZeros;
    }
  }
  return operations;
}

bool computeBestOrdering(const MatrixStructure& pattern,
                         const std::vector<int>& blockSizes,
                         const OrderingFunction& orderingFunction,
                         VectorXI& ordering) {
  const int n = pattern.n;
  assert(static_cast<int>(blockSizes.size()) == n);
  if (n == 0) {
    ordering.resize(0);
    return true;
  }
  if (!orderingFunction(pattern, ordering)) return false;

  double bestOperations = choleskyOperations(pattern, blockSizes, ordering);
  // more orderings do not pay off if the decomposition is cheap
  const double symmetricNonZeros = (2. * pattern.Ap[n]) - n;
  if (bestOperations <
      kMaxOrderings * kOperationsPerOrdering * symmetricNonZeros)
    return true;

  // default seed to be reproducible
  // NOLINTNEXTLINE(bugprone-random-generator-seed)
  std::mt19937 generator;
  std::vector<int> position(n);
  std::iota(position.begin(), position.end(), 0);
  std::vector<int> column(n);
  MatrixStructure shuffled;
  VectorXI candidate;
  for (int i = 1; i < kMaxOrderings; ++i) {
    // std::shuffle depends on the implementation of the standard library
    for (int k = n - 1; k > 0; --k)
      std::swap(position[k], position[generator() % (k + 1)]);
    for (int k = 0; k < n; ++k) column[position[k]] = k;
    permutePattern(pattern, position, shuffled);
    if (!orderingFunction(shuffled, candidate)) continue;

    for (int k = 0; k < n; ++k) candidate(k) = column[candidate(k)];
    const double operations =
        choleskyOperations(pattern, blockSizes, candidate);
    if (operations < bestOperations) {
      bestOperations = operations;
      ordering.swap(candidate);
    }
  }
  return true;
}

}  // namespace g2o
