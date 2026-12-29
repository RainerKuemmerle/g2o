// g2o - General Graph Optimization
// Copyright (C) 2014 R. Kuemmerle, G. Grisetti, W. Burgard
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

#ifndef EVALUATE_JACOBIAN_H
#define EVALUATE_JACOBIAN_H

#include <algorithm>
#include <cstddef>
#include <functional>
#include <vector>

#include "Eigen/Core"
#include "eigen_matcher.h"
#include "gmock/gmock.h"

#include "g2o/core/base_binary_edge.h"
#include "g2o/core/base_unary_edge.h"
#include "g2o/core/base_variable_sized_edge.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/jacobian_workspace.h"

namespace g2o {

using EpsilonFunction = std::function<double(const double, const double)>;

namespace internal {
static EpsilonFunction epsilon = [](const double, const double) {
  return 1e-6;
};

/**
 * @brief Matcher for testing Numeric and Analytic Jacobian to be approximately
 * equal.
 */
MATCHER_P2(JacobianApproxEqual, expect, prec,
           std::string(negation ? "isn't" : "is") + " approx equal to" +
               ::testing::PrintToString(expect)) {
  if (arg.size() != expect.size()) return false;
  for (int j = 0; j < arg.size(); ++j) {
    double diff = std::abs(arg(j) - expect(j));
    if (diff > prec(arg(j), expect(j))) return false;
  }
  return true;
}
}  // namespace internal

template <typename EdgeType>
void evaluateJacobianUnary(EdgeType& e, JacobianWorkspace& jacobianWorkspace,
                           JacobianWorkspace& numericJacobianWorkspace,
                           const EpsilonFunction& eps = internal::epsilon) {
  numericJacobianWorkspace.updateSize(e);
  numericJacobianWorkspace.allocate();
  jacobianWorkspace.updateSize(e);
  jacobianWorkspace.allocate();

  // Compute the analytic Jacobian into the numeric workspace first, then take
  // an explicit deep copy before the numeric linearization overwrites it.
  e.BaseUnaryEdge<EdgeType::kDimension, typename EdgeType::Measurement,
                  typename EdgeType::VertexXiType>::
      linearizeOplus(numericJacobianWorkspace);
  const int numElems =
      EdgeType::kDimension * EdgeType::VertexXiType::kDimension;
  std::copy_n(numericJacobianWorkspace.workspaceForVertex(0), numElems,
              jacobianWorkspace.workspaceForVertex(0));

  // compute the numeric Jacobian into the numericJacobianWorkspace workspace as
  // setup by the previous call
  e.BaseUnaryEdge<EdgeType::kDimension, typename EdgeType::Measurement,
                  typename EdgeType::VertexXiType>::linearizeOplus();

  // compare the Jacobians
  VectorX::ConstMapType n(numericJacobianWorkspace.workspaceForVertex(0),
                          numElems);
  VectorX::ConstMapType a(jacobianWorkspace.workspaceForVertex(0), numElems);
  EXPECT_THAT(internal::print_wrap(a),
              internal::JacobianApproxEqual(internal::print_wrap(n), eps));
}

template <typename EdgeType>
void evaluateJacobian(EdgeType& e, JacobianWorkspace& jacobianWorkspace,
                      JacobianWorkspace& numericJacobianWorkspace,
                      const EpsilonFunction& eps = internal::epsilon) {
  numericJacobianWorkspace.updateSize(e);
  numericJacobianWorkspace.allocate();
  jacobianWorkspace.updateSize(e);
  jacobianWorkspace.allocate();

  // Compute the analytic Jacobian into the numeric workspace first, then take
  // an explicit deep copy before the numeric linearization overwrites it.
  e.BaseBinaryEdge<EdgeType::kDimension, typename EdgeType::Measurement,
                   typename EdgeType::VertexXiType,
                   typename EdgeType::VertexXjType>::
      linearizeOplus(numericJacobianWorkspace);
  for (int i = 0; i < 2; ++i) {
    const int numElems =
        EdgeType::kDimension * (i == 0 ? EdgeType::VertexXiType::kDimension
                                       : EdgeType::VertexXjType::kDimension);
    std::copy_n(numericJacobianWorkspace.workspaceForVertex(i), numElems,
                jacobianWorkspace.workspaceForVertex(i));
  }

  // compute the numeric Jacobian into the numericJacobianWorkspace workspace as
  // setup by the previous call
  e.BaseBinaryEdge<EdgeType::kDimension, typename EdgeType::Measurement,
                   typename EdgeType::VertexXiType,
                   typename EdgeType::VertexXjType>::linearizeOplus();

  // compare the two Jacobians
  for (int i = 0; i < 2; ++i) {
    int numElems = EdgeType::kDimension;
    numElems *= i == 0 ? EdgeType::VertexXiType::kDimension
                       : EdgeType::VertexXjType::kDimension;
    VectorX::ConstMapType n(numericJacobianWorkspace.workspaceForVertex(i),
                            numElems);
    VectorX::ConstMapType a(jacobianWorkspace.workspaceForVertex(i), numElems);
    EXPECT_THAT(internal::print_wrap(a),
                internal::JacobianApproxEqual(internal::print_wrap(n), eps));
  }
}

template <int D, typename E>
void evaluateJacobianVariable(BaseVariableSizedEdge<D, E>& e,
                              JacobianWorkspace& jacobianWorkspace,
                              const EpsilonFunction& eps = internal::epsilon) {
  jacobianWorkspace.updateSize(e);
  jacobianWorkspace.allocate();
  // map the Jacobians and overwrite them, so that entries which are not written
  // by the edge, e.g., in the zero blocks, are detected
  e.linearizeOplus(jacobianWorkspace);
  std::vector<MatrixX> analytic;
  for (std::size_t i = 0; i < e.vertices().size(); ++i) {
    MatrixX garbage = e.jacobian(i);
    garbage.setConstant(1e9);
    e.setJacobian(i, garbage);
  }
  e.linearizeOplus(jacobianWorkspace);
  for (std::size_t i = 0; i < e.vertices().size(); ++i)
    analytic.emplace_back(e.jacobian(i));

  // compute the numeric Jacobians into the mapped workspace
  e.BaseVariableSizedEdge<D, E>::linearizeOplus();

  for (std::size_t i = 0; i < e.vertices().size(); ++i) {
    const MatrixX numeric = e.jacobian(i);
    EXPECT_THAT(
        internal::print_wrap(analytic[i]),
        internal::JacobianApproxEqual(internal::print_wrap(numeric), eps))
        << "vertex " << i;
  }
}

}  // namespace g2o

#endif
