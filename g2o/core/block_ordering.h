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

#ifndef G2O_BLOCK_ORDERING_H
#define G2O_BLOCK_ORDERING_H

#include <functional>
#include <vector>

#include "g2o/core/eigen_types.h"
#include "g2o/core/g2o_core_api.h"
#include "g2o/core/matrix_structure.h"

namespace g2o {

/**
 * Computes a fill-in reducing ordering for the upper triangle of a symmetric
 * pattern, e.g., by AMD. Element k of the result is the column which is placed
 * at position k. Returns false on failure.
 */
using OrderingFunction =
    std::function<bool(const MatrixStructure& pattern, VectorXI& ordering)>;

/**
 * The number of operations of the Cholesky decomposition for the given
 * ordering, i.e., the sum of the squared number of non-zeros of the columns of
 * the factor. Only considers the pattern.
 * @param pattern upper triangle of the block matrix
 * @param blockSizes the dimension of each block
 * @param ordering the block placed at each position
 */
[[nodiscard]] G2O_CORE_API double choleskyOperations(
    const MatrixStructure& pattern, const std::vector<int>& blockSizes,
    const VectorXI& ordering);

/**
 * Select the best of several fill-in reducing orderings.
 *
 * AMD breaks ties by the numbering of the blocks, which has a large influence
 * on some problems. Hence, the ordering function is also applied to random
 * numberings, if the decomposition is expensive compared to computing an
 * ordering. The ordering requiring the least operations is used. The result is
 * never worse than applying the ordering function once, and is reproducible.
 *
 * @param pattern upper triangle of the block matrix
 * @param blockSizes the dimension of each block
 * @param orderingFunction function computing a single ordering
 * @param ordering the block placed at each position (output)
 * @returns false, if no ordering was computed
 */
G2O_CORE_API bool computeBestOrdering(const MatrixStructure& pattern,
                                      const std::vector<int>& blockSizes,
                                      const OrderingFunction& orderingFunction,
                                      VectorXI& ordering);

}  // namespace g2o

#endif
