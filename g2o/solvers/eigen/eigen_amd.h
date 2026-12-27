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

#ifndef G2O_EIGEN_AMD_H
#define G2O_EIGEN_AMD_H

#include <vector>

#include "Eigen/Core"
#include "Eigen/OrderingMethods"
#include "Eigen/SparseCore"

#include "g2o/core/eigen_types.h"
#include "g2o/core/matrix_structure.h"

namespace g2o {

//! fill-in reducing ordering by the AMD of Eigen, see OrderingFunction
inline bool eigenAmd(const MatrixStructure& pattern, VectorXI& ordering) {
  using SparseMatrix = Eigen::SparseMatrix<double, Eigen::ColMajor>;
  const int nonZeros = pattern.Ap[pattern.n];
  const std::vector<double> values(nonZeros, 0.);  // not used by AMD
  const SparseMatrix matrix = Eigen::Map<const SparseMatrix>(
      pattern.n, pattern.n, nonZeros, pattern.Ap, pattern.Aii, values.data());
  Eigen::PermutationMatrix<Eigen::Dynamic, Eigen::Dynamic> permutation;
  Eigen::AMDOrdering<SparseMatrix::StorageIndex>()(matrix, permutation);
  ordering = permutation.indices();
  return true;
}

}  // namespace g2o

#endif
