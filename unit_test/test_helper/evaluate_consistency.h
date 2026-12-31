// g2o - General Graph Optimization
// All rights reserved.
//
// Check OptimizableGraph::Edge::evaluate() of an edge.

#ifndef G2O_UNIT_TEST_EVALUATE_CONSISTENCY_H
#define G2O_UNIT_TEST_EVALUATE_CONSISTENCY_H

#include <algorithm>
#include <cmath>
#include <vector>

#include "gtest/gtest.h"

#include "g2o/core/eigen_types.h"
#include "g2o/core/jacobian_workspace.h"
#include "g2o/core/optimizable_graph.h"

namespace g2o::internal {

inline void expectClose(const MatrixX& actual, const MatrixX& expected,
                        double tolerance) {
  ASSERT_EQ(actual.rows(), expected.rows());
  ASSERT_EQ(actual.cols(), expected.cols());
  const double scale = std::max(1., expected.cwiseAbs().maxCoeff());
  EXPECT_LE((actual - expected).cwiseAbs().maxCoeff(), tolerance * scale)
      << "actual\n"
      << actual << "\nexpected\n"
      << expected;
}

/**
 * The error has to be the same with and without Jacobians and analytic
 * Jacobians have to agree with numeric ones. The vertices, parameters and
 * measurement of the edge have to be set and the caches be up to date.
 *
 * @param analytic whether the edge is expected to provide Jacobians
 * @param errorTolerance relative difference of the two errors, 0 for identical
 */
template <typename EdgeType>
void expectConsistentEvaluation(EdgeType& e, bool analytic,
                                double errorTolerance = 0.) {
  constexpr double kGarbage = 1234.5;
  constexpr double kJacobianTolerance = 1e-5;
  JacobianWorkspace workspace;
  workspace.updateSize(e);
  ASSERT_TRUE(workspace.allocate());
  e.linearizeOplus(workspace);  // maps the Jacobians, which persists

  const int numVertices = static_cast<int>(e.vertices().size());
  const auto vertex = [&e](int i) {
    return static_cast<const OptimizableGraph::Vertex*>(e.vertices()[i].get());
  };
  const auto fillGarbage = [&]() {
    for (int i = 0; i < numVertices; ++i)
      VectorX::MapType(workspace.workspaceForVertex(i),
                       e.dimension() * vertex(i)->dimension())
          .setConstant(kGarbage);
    VectorX::MapType(e.errorData(), e.dimension()).setConstant(kGarbage);
  };
  const auto error = [&e]() {
    return MatrixX(VectorX::ConstMapType(e.errorData(), e.dimension()));
  };

  fillGarbage();
  e.evaluate(false);
  const MatrixX expectedError = error();

  fillGarbage();
  ASSERT_EQ(e.evaluate(true), analytic);
  if (errorTolerance == 0.)
    EXPECT_EQ(error(), expectedError);
  else
    expectClose(error(), expectedError, errorTolerance);

  std::vector<MatrixX> jacobians;
  for (int i = 0; i < numVertices; ++i) jacobians.emplace_back(e.jacobian(i));

  const MatrixX errorBefore = error();
  e.computeNumericJacobians();
  EXPECT_EQ(error(), errorBefore);  // restored
  if (analytic) {
    for (int i = 0; i < numVertices; ++i) {
      if (vertex(i)->fixed()) continue;
      SCOPED_TRACE(i);
      expectClose(jacobians[i], e.jacobian(i), kJacobianTolerance);
    }
  }
  e.releaseJacobians();
}

//! as expectConsistentEvaluation() for all combinations of fixed vertices
template <typename EdgeType>
void expectConsistentEvaluationForFixed(EdgeType& e, bool analytic,
                                        double errorTolerance = 0.) {
  const int numVertices = static_cast<int>(e.vertices().size());
  for (int mask = 0; mask < (1 << numVertices); ++mask) {
    SCOPED_TRACE(mask);
    for (int i = 0; i < numVertices; ++i)
      static_cast<OptimizableGraph::Vertex*>(e.vertices()[i].get())
          ->setFixed((mask & (1 << i)) != 0);
    expectConsistentEvaluation(e, analytic, errorTolerance);
  }
  for (const auto& v : e.vertices())
    static_cast<OptimizableGraph::Vertex*>(v.get())->setFixed(false);
}

}  // namespace g2o::internal

#endif
