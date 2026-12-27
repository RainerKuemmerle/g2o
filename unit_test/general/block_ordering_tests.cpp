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

#include <algorithm>
#include <cstddef>
#include <random>
#include <set>
#include <utility>
#include <vector>

#include "gtest/gtest.h"

#include "g2o/core/block_ordering.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/matrix_structure.h"
#include "g2o/solvers/eigen/eigen_amd.h"

namespace {

//! upper triangle including the diagonal
void fillPattern(int n, const std::set<std::pair<int, int>>& edges,
                 g2o::MatrixStructure& pattern) {
  pattern.alloc(n, n + static_cast<int>(edges.size()));
  int nz = 0;
  for (int c = 0; c < n; ++c) {
    pattern.Ap[c] = nz;
    for (int r = 0; r < c; ++r)
      if (edges.count({r, c}) > 0) pattern.Aii[nz++] = r;
    pattern.Aii[nz++] = c;
  }
  pattern.Ap[n] = nz;
}

std::set<std::pair<int, int>> randomEdges(int n, size_t num, unsigned seed) {
  std::mt19937 generator(seed);
  std::set<std::pair<int, int>> edges;
  while (edges.size() < num) {
    const int i = static_cast<int>(generator() % n);
    const int j = static_cast<int>(generator() % n);
    if (i != j) edges.emplace(std::min(i, j), std::max(i, j));
  }
  return edges;
}

//! the operations by explicitly eliminating one block after the other
double eliminate(int n, const std::set<std::pair<int, int>>& edges,
                 const std::vector<int>& sizes, const g2o::VectorXI& ordering) {
  std::vector<std::set<int>> neighbors(n);
  for (const auto& [i, j] : edges) {
    neighbors[i].insert(j);
    neighbors[j].insert(i);
  }
  double operations = 0;
  for (int k = 0; k < n; ++k) {
    const int v = ordering(k);
    int rows = 0;
    for (const int u : neighbors[v]) {
      rows += sizes[u];
      neighbors[u].erase(v);
      for (const int w : neighbors[v])
        if (w != u) neighbors[u].insert(w);
    }
    for (int s = 1; s <= sizes[v]; ++s) operations += (rows + s) * (rows + s);
  }
  return operations;
}

}  // namespace

TEST(BlockOrdering, OperationsMatchElimination) {
  constexpr int kNum = 40;
  for (unsigned seed = 0; seed < 10; ++seed) {
    const auto edges = randomEdges(kNum, 20 + 10 * seed, seed);
    g2o::MatrixStructure pattern;
    fillPattern(kNum, edges, pattern);
    std::vector<int> sizes(kNum);
    for (int i = 0; i < kNum; ++i) sizes[i] = 1 + (i % 6);

    g2o::VectorXI ordering = g2o::VectorXI::LinSpaced(kNum, 0, kNum - 1);
    EXPECT_DOUBLE_EQ(eliminate(kNum, edges, sizes, ordering),
                     g2o::choleskyOperations(pattern, sizes, ordering));
    ASSERT_TRUE(g2o::eigenAmd(pattern, ordering));
    EXPECT_DOUBLE_EQ(eliminate(kNum, edges, sizes, ordering),
                     g2o::choleskyOperations(pattern, sizes, ordering));
  }
}

TEST(BlockOrdering, SelectsBestOrdering) {
  constexpr int kNum = 200;
  const std::vector<int> sizes(kNum, 6);
  int improved = 0;
  for (unsigned seed = 0; seed < 5; ++seed) {
    g2o::MatrixStructure pattern;
    fillPattern(kNum, randomEdges(kNum, 600, seed), pattern);

    // observe the number of calls and the result of a single AMD
    int calls = 0;
    g2o::VectorXI single;
    const auto amd = [&](const g2o::MatrixStructure& p, g2o::VectorXI& o) {
      const bool ok = g2o::eigenAmd(p, o);
      if (calls++ == 0) single = o;
      return ok;
    };
    g2o::VectorXI best;
    ASSERT_TRUE(g2o::computeBestOrdering(pattern, sizes, amd, best));
    EXPECT_EQ(8, calls);
    const double single_operations =
        g2o::choleskyOperations(pattern, sizes, single);
    const double operations = g2o::choleskyOperations(pattern, sizes, best);
    EXPECT_LE(operations, single_operations);
    if (operations < single_operations) ++improved;

    // is a permutation
    const std::set<int> blocks(best.begin(), best.end());
    EXPECT_EQ(kNum, static_cast<int>(blocks.size()));
    EXPECT_EQ(0, *blocks.begin());
    EXPECT_EQ(kNum - 1, *blocks.rbegin());

    // is reproducible
    g2o::VectorXI again;
    ASSERT_TRUE(g2o::computeBestOrdering(pattern, sizes, g2o::eigenAmd, again));
    EXPECT_EQ(best, again);
  }
  EXPECT_GT(improved, 0);
}

TEST(BlockOrdering, SingleOrderingIfCheap) {
  constexpr int kNum = 200;
  g2o::MatrixStructure pattern;
  fillPattern(kNum, randomEdges(kNum, 250, 1), pattern);
  int calls = 0;
  const auto amd = [&](const g2o::MatrixStructure& p, g2o::VectorXI& o) {
    ++calls;
    return g2o::eigenAmd(p, o);
  };
  g2o::VectorXI ordering;
  ASSERT_TRUE(g2o::computeBestOrdering(pattern, std::vector<int>(kNum, 3), amd,
                                       ordering));
  EXPECT_EQ(1, calls);
  g2o::VectorXI expected;
  ASSERT_TRUE(g2o::eigenAmd(pattern, expected));
  EXPECT_EQ(expected, ordering);
}

TEST(BlockOrdering, FailingFunction) {
  constexpr int kNum = 200;
  g2o::MatrixStructure pattern;
  fillPattern(kNum, randomEdges(kNum, 600, 1), pattern);
  const std::vector<int> sizes(kNum, 6);
  g2o::VectorXI ordering;
  EXPECT_FALSE(g2o::computeBestOrdering(
      pattern, sizes,
      [](const g2o::MatrixStructure&, g2o::VectorXI&) { return false; },
      ordering));

  // only the first ordering is required
  int calls = 0;
  EXPECT_TRUE(g2o::computeBestOrdering(
      pattern, sizes,
      [&](const g2o::MatrixStructure& p, g2o::VectorXI& o) {
        return calls++ == 0 && g2o::eigenAmd(p, o);
      },
      ordering));
  g2o::VectorXI expected;
  ASSERT_TRUE(g2o::eigenAmd(pattern, expected));
  EXPECT_EQ(expected, ordering);
}

TEST(BlockOrdering, Empty) {
  const g2o::MatrixStructure pattern;
  g2o::VectorXI ordering;
  EXPECT_TRUE(g2o::computeBestOrdering(pattern, {}, g2o::eigenAmd, ordering));
  EXPECT_EQ(0, ordering.size());
}
