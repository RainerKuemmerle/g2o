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
#include <cstddef>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"

#include "g2o/core/auto_differentiation.h"
#include "g2o/core/base_binary_edge.h"
#include "g2o/core/base_dynamic_vertex.h"
#include "g2o/core/base_unary_edge.h"
#include "g2o/core/base_variable_sized_edge.h"
#include "g2o/core/block_solver.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/jacobian_workspace.h"
#include "g2o/core/optimization_algorithm_gauss_newton.h"
#include "g2o/core/robust_kernel_impl.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/solvers/eigen/linear_solver_eigen.h"
#include "g2o/types/slam2d/edge_se2.h"
#include "g2o/types/slam2d/edge_se2_prior.h"
#include "g2o/types/slam2d/vertex_se2.h"

namespace {

class DynamicVertex
    : public g2o::BaseDynamicVertex<DynamicVertex, g2o::VectorX> {
 public:
  void oplusImpl(const g2o::VectorX::MapType& update) { estimate_ += update; }

 protected:
  bool setDimensionImpl(int newDimension) override {
    estimate_.setZero(newDimension);
    return true;
  }
};

//! error is the sum of the first two entries of all vertices
class VariableEdge : public g2o::BaseVariableSizedEdge<2, g2o::Vector2> {
 public:
  void computeError() override {
    error_ = -measurement_;
    for (const auto& v : vertices_)
      error_ +=
          static_cast<const DynamicVertex*>(v.get())->estimate().head<2>();
  }
};

class DynamicUnaryEdge
    : public g2o::BaseUnaryEdge<2, g2o::Vector2, DynamicVertex> {
 public:
  void computeError() override {
    error_ = vertexXnRaw<0>()->estimate().head<2>() - measurement_;
  }
};

class AutoDiffEdge : public g2o::BaseBinaryEdge<3, g2o::Vector3, g2o::VertexSE2,
                                                g2o::VertexSE2> {
 public:
  template <typename T>
  bool operator()(const T* a, const T* b, T* error) const {
    for (int i = 0; i < 3; ++i) error[i] = b[i] - a[i] - T(measurement_[i]);
    return true;
  }
  void computeError() override {
    error_ = vertexXnRaw<1>()->estimate().toVector() -
             vertexXnRaw<0>()->estimate().toVector() - measurement_;
  }
  G2O_MAKE_AUTO_AD_LINEARIZEOPLUS_BY_GET
};

std::shared_ptr<g2o::VertexSE2> makeVertex(int id, double x, double y,
                                           double theta) {
  auto v = std::make_shared<g2o::VertexSE2>();
  v->setId(id);
  v->setEstimate(g2o::SE2(x, y, theta));
  return v;
}

std::shared_ptr<g2o::EdgeSE2> makeEdge(
    const std::shared_ptr<g2o::VertexSE2>& from,
    const std::shared_ptr<g2o::VertexSE2>& to) {
  auto e = std::make_shared<g2o::EdgeSE2>();
  e->setVertex(0, from);
  e->setVertex(1, to);
  e->setMeasurement(g2o::SE2(1., 0., 0.1));
  e->setInformation(g2o::Matrix3::Identity());
  return e;
}

std::shared_ptr<DynamicVertex> makeDynamicVertex(int id, int dimension) {
  auto v = std::make_shared<DynamicVertex>();
  v->setId(id);
  v->setDimension(dimension);
  return v;
}

//! Jacobians computed with an external workspace, copied
std::vector<g2o::MatrixX> workspaceJacobians(g2o::OptimizableGraph::Edge& e,
                                             g2o::EdgeSE2& typed) {
  g2o::JacobianWorkspace workspace;
  workspace.updateSize(e);
  workspace.allocate();
  e.computeError();
  e.linearizeOplus(workspace);
  std::vector<g2o::MatrixX> result = {typed.jacobian(0), typed.jacobian(1)};
  e.releaseJacobians();
  return result;
}

class ThrowingEdge : public g2o::EdgeSE2 {
 public:
  void linearizeOplus() override { throw std::runtime_error("linearize"); }
};

class ThrowingVariableEdge : public VariableEdge {
 public:
  void linearizeOplus() override { throw std::runtime_error("linearize"); }
};

//! records the calls of the default implementation in the base class
class DirectEdge : public g2o::OptimizableGraph::Edge {
 public:
  std::string calls;
  bool throws = false;

  void linearizeOplus(g2o::JacobianWorkspace& /*workspace*/) override {
    calls += 'l';
    if (throws) throw std::runtime_error("linearize");
  }
  void constructQuadraticForm() override { calls += 'c'; }
  void releaseJacobians() override { calls += 'r'; }

  void computeError() override {}
  bool setMeasurementData(const double* /*m*/) override { return false; }
  bool getMeasurementData(double* /*m*/) const override { return false; }
  [[nodiscard]] int measurementDimension() const override { return 0; }
  [[nodiscard]] int measurementDimensionAtCompileTime() const override {
    return 0;
  }
  [[nodiscard]] int minimalMeasurementDimension() const override { return 0; }
  [[nodiscard]] int dimensionAtCompileTime() const override { return 0; }
  [[nodiscard]] const double* errorData() const override { return nullptr; }
  double* errorData() override { return nullptr; }
  [[nodiscard]] const double* informationData() const override {
    return nullptr;
  }
  double* informationData() override { return nullptr; }
  [[nodiscard]] double chi2() const override { return 0.; }
  void mapHessianMemory(double* /*d*/, int /*i*/, int /*j*/,
                        bool /*rowMajor*/) override {}
};

/**
 * Build the quadratic form of a single edge.
 * @return the Hessian blocks followed by the b vectors of the vertices
 */
std::vector<g2o::MatrixX> quadraticForm(g2o::OptimizableGraph::Edge& e,
                                        bool singleCall) {
  std::vector<g2o::OptimizableGraph::Vertex*> vertices;
  for (const auto& v : e.vertices())
    vertices.push_back(static_cast<g2o::OptimizableGraph::Vertex*>(v.get()));
  const int n = static_cast<int>(vertices.size());

  std::vector<g2o::MatrixX> result;
  result.reserve(n * n + n);  // the memory is mapped, do not reallocate
  for (auto* v : vertices) {
    result.emplace_back(g2o::MatrixX::Zero(v->dimension(), v->dimension()));
    v->clearQuadraticForm();
    v->mapHessianMemory(result.back().data());
  }
  for (int j = 1; j < n; ++j) {
    for (int i = 0; i < j; ++i) {
      result.emplace_back(g2o::MatrixX::Zero(vertices[i]->dimension(),
                                             vertices[j]->dimension()));
      e.mapHessianMemory(result.back().data(), i, j, false);
    }
  }

  g2o::JacobianWorkspace workspace;
  workspace.updateSize(e);
  workspace.allocate();
  e.computeError();
  if (singleCall) {
    e.linearizeAndConstructQuadraticForm(workspace);
  } else {
    e.linearizeOplus(workspace);
    e.constructQuadraticForm();
    e.releaseJacobians();
  }

  for (auto* v : vertices)
    result.emplace_back(g2o::VectorX::MapType(v->bData(), v->dimension()));
  return result;
}

template <typename EdgeType>
void expectSameQuadraticForm(EdgeType& e) {
  const auto expected = quadraticForm(e, false);
  const auto actual = quadraticForm(e, true);
  ASSERT_EQ(actual.size(), expected.size());
  for (size_t i = 0; i < actual.size(); ++i)
    EXPECT_TRUE(actual[i].isApprox(expected[i], 1e-12)) << "block " << i;
  EXPECT_FALSE(actual.back().isZero());
  for (size_t i = 0; i < e.vertices().size(); ++i)
    EXPECT_EQ(e.jacobian(static_cast<int>(i)).size(), 0);
}

}  // namespace

TEST(EdgeJacobians, SingleCallFixedSized) {
  auto v0 = makeVertex(0, 0.1, 0.2, 0.3);
  auto v1 = makeVertex(1, 1., 0.5, 0.2);
  auto binary = makeEdge(v0, v1);
  expectSameQuadraticForm(*binary);
  binary->setRobustKernel(std::make_shared<g2o::RobustKernelHuber>());
  binary->robustKernel()->setDelta(0.1);
  expectSameQuadraticForm(*binary);
  v0->setFixed(true);
  expectSameQuadraticForm(*binary);

  g2o::EdgeSE2Prior unary;
  unary.setVertex(0, makeVertex(2, 0.1, 0.2, 0.3));
  unary.setMeasurement(g2o::SE2());
  unary.setInformation(g2o::Matrix3::Identity());
  expectSameQuadraticForm(unary);

  auto v = makeDynamicVertex(3, 4);
  v->setEstimate(g2o::VectorX::Ones(4));
  DynamicUnaryEdge dynamic;
  dynamic.setVertex(0, v);
  dynamic.setMeasurement(g2o::Vector2::Zero());
  dynamic.setInformation(g2o::Matrix2::Identity());
  expectSameQuadraticForm(dynamic);
}

TEST(EdgeJacobians, SingleCallVariableSized) {
  VariableEdge e;
  e.setMeasurement(g2o::Vector2::Ones());
  e.setInformation(g2o::Matrix2::Identity());
  e.resize(3);
  for (int i = 0; i < 3; ++i) e.setVertex(i, makeDynamicVertex(i, i + 2));
  expectSameQuadraticForm(e);
  e.setRobustKernel(std::make_shared<g2o::RobustKernelHuber>());
  e.robustKernel()->setDelta(0.1);
  expectSameQuadraticForm(e);
  static_cast<g2o::OptimizableGraph::Vertex*>(e.vertex(0).get())
      ->setFixed(true);
  expectSameQuadraticForm(e);
}

TEST(EdgeJacobians, SingleCallReleasesOnException) {
  ThrowingEdge fixedSize;
  fixedSize.setVertex(0, makeVertex(0, 0., 0., 0.));
  fixedSize.setVertex(1, makeVertex(1, 1., 0., 0.));
  g2o::JacobianWorkspace workspace;
  workspace.updateSize(fixedSize);
  workspace.allocate();
  EXPECT_THROW(fixedSize.linearizeAndConstructQuadraticForm(workspace),
               std::runtime_error);
  EXPECT_EQ(fixedSize.jacobian(0).size(), 0);
  EXPECT_EQ(fixedSize.jacobian(1).size(), 0);

  ThrowingVariableEdge variable;
  variable.setMeasurement(g2o::Vector2::Zero());
  variable.resize(2);
  variable.setVertex(0, makeDynamicVertex(2, 2));
  variable.setVertex(1, makeDynamicVertex(3, 3));
  workspace.updateSize(variable);
  workspace.allocate();
  EXPECT_THROW(variable.linearizeAndConstructQuadraticForm(workspace),
               std::runtime_error);
  EXPECT_EQ(variable.jacobian(0).size(), 0);
  EXPECT_EQ(variable.jacobian(1).size(), 0);
}

TEST(EdgeJacobians, SingleCallDefaultImplementation) {
  g2o::JacobianWorkspace workspace;
  DirectEdge e;
  e.linearizeAndConstructQuadraticForm(workspace);
  EXPECT_EQ(e.calls, "lcr");

  e.calls.clear();
  e.throws = true;
  EXPECT_THROW(e.linearizeAndConstructQuadraticForm(workspace),
               std::runtime_error);
  EXPECT_EQ(e.calls, "lr");
}

TEST(EdgeJacobians, SetJacobianOfIncompleteEdgeThrows) {
  g2o::EdgeSE2 fixedSize;
  g2o::MatrixX jacobian = g2o::MatrixX::Zero(3, 3);
  EXPECT_THROW(fixedSize.setJacobian(0, jacobian), std::runtime_error);

  VariableEdge variable;
  variable.resize(2);
  variable.setVertex(0, makeDynamicVertex(0, 2));
  jacobian.setZero(2, 2);
  // the vertex itself or another one is missing
  EXPECT_THROW(variable.setJacobian(1, jacobian), std::runtime_error);
  EXPECT_THROW(variable.setJacobian(0, jacobian), std::runtime_error);
}

TEST(EdgeJacobians, FixedSizedBinary) {
  auto e = makeEdge(makeVertex(0, 0.1, 0.2, 0.3), makeVertex(1, 1., 0.5, 0.2));
  EXPECT_EQ(e->jacobian(0).size(), 0);
  EXPECT_EQ(e->jacobian(1).size(), 0);

  const auto expected = workspaceJacobians(*e, *e);
  EXPECT_EQ(e->jacobian(0).size(), 0);
  e->computeJacobians();
  EXPECT_EQ(e->jacobian(0), expected[0]);
  EXPECT_EQ(e->jacobian(1), expected[1]);
  EXPECT_EQ(e->jacobian(5).size(), 0);

  e->releaseJacobians();
  EXPECT_EQ(e->jacobian(0).size(), 0);
}

TEST(EdgeJacobians, IncompleteEdge) {
  g2o::EdgeSE2 e;
  e.computeJacobians();
  EXPECT_EQ(e.jacobian(0).size(), 0);
  g2o::MatrixX j = g2o::MatrixX::Identity(3, 3);
  EXPECT_THROW(e.setJacobian(0, j), std::runtime_error);
}

TEST(EdgeJacobians, SetJacobianAndNumericWithoutWorkspace) {
  auto v0 = makeVertex(0, 0.1, 0.2, 0.3);
  auto v1 = makeVertex(1, 1., 0.5, 0.2);
  auto e = makeEdge(v0, v1);
  const g2o::MatrixX j0 = g2o::MatrixX::Constant(3, 3, 1.);
  const g2o::MatrixX j1 = g2o::MatrixX::Constant(3, 3, 2.);
  g2o::MatrixX aux = j0;
  e->setJacobian(0, aux);
  aux = j1;
  e->setJacobian(1, aux);
  EXPECT_EQ(e->jacobian(0), j0);
  EXPECT_EQ(e->jacobian(1), j1);

  e->releaseJacobians();
  e->computeError();
  e->g2o::BaseBinaryEdge<3, g2o::SE2, g2o::VertexSE2,
                         g2o::VertexSE2>::linearizeOplus();
  EXPECT_EQ(e->jacobian(0).rows(), 3);
  const g2o::MatrixX numeric = e->jacobian(1);
  e->computeJacobians();
  EXPECT_TRUE(e->jacobian(1).isApprox(numeric, 1e-5));
}

TEST(EdgeJacobians, IndependentAndOutliveVertices) {
  auto e1 = makeEdge(makeVertex(0, 0., 0., 0.), makeVertex(1, 1., 0., 0.));
  auto e2 = makeEdge(makeVertex(2, 0., 0., 1.), makeVertex(3, 2., 1., 0.));
  e1->computeJacobians();
  const g2o::MatrixX first = e1->jacobian(0);
  e2->computeJacobians();
  EXPECT_EQ(e1->jacobian(0), first);
  EXPECT_NE(e2->jacobian(0), first);
}

TEST(EdgeJacobians, UnaryAndDynamicVertex) {
  g2o::EdgeSE2Prior prior;
  prior.setVertex(0, makeVertex(0, 0.1, 0.2, 0.3));
  prior.setMeasurement(g2o::SE2());
  prior.computeJacobians();
  EXPECT_EQ(prior.jacobian(0).rows(), 3);
  EXPECT_EQ(prior.jacobian(0).cols(), 3);

  auto v = makeDynamicVertex(1, 3);
  DynamicUnaryEdge e;
  e.setVertex(0, v);
  e.setMeasurement(g2o::Vector2::Zero());
  EXPECT_EQ(e.jacobian(0).size(), 0);
  e.computeJacobians();
  ASSERT_EQ(e.jacobian(0).cols(), 3);
  EXPECT_TRUE(e.jacobian(0).isApprox(g2o::MatrixX::Identity(2, 3), 1e-5));

  v->setDimension(5);
  g2o::MatrixX j = g2o::MatrixX::Constant(2, 5, 3.);
  e.setJacobian(0, j);
  EXPECT_EQ(e.jacobian(0), j);
  v->setDimension(7);
  e.computeJacobians();
  EXPECT_EQ(e.jacobian(0).cols(), 7);
}

TEST(EdgeJacobians, VariableSizedResize) {
  VariableEdge e;
  e.setMeasurement(g2o::Vector2::Zero());
  e.resize(2);
  EXPECT_EQ(e.jacobian(0).size(), 0);
  e.computeJacobians();  // vertices not set
  EXPECT_EQ(e.jacobian(0).size(), 0);
  e.setVertex(0, makeDynamicVertex(0, 2));
  e.setVertex(1, makeDynamicVertex(1, 3));
  e.computeJacobians();
  EXPECT_TRUE(e.jacobian(0).isApprox(g2o::MatrixX::Identity(2, 2), 1e-5));
  EXPECT_TRUE(e.jacobian(1).isApprox(g2o::MatrixX::Identity(2, 3), 1e-5));
  EXPECT_THROW(static_cast<void>(e.jacobian(2)), std::out_of_range);

  e.resize(3);
  auto v = makeDynamicVertex(2, 8);
  e.setVertex(2, v);
  g2o::MatrixX j = g2o::MatrixX::Constant(2, 8, 4.);
  e.setJacobian(2, j);
  EXPECT_EQ(e.jacobian(2), j);
  EXPECT_EQ(e.jacobian(1).cols(), 3);
  EXPECT_THROW(e.setJacobian(3, j), std::out_of_range);

  e.releaseJacobians();
  EXPECT_EQ(e.jacobian(2).size(), 0);
  e.computeError();
  e.g2o::BaseVariableSizedEdge<2, g2o::Vector2>::linearizeOplus();
  EXPECT_EQ(e.jacobian(2).cols(), 8);
}

TEST(EdgeJacobians, AutoDiff) {
  AutoDiffEdge e;
  e.setVertex(0, makeVertex(0, 0.1, 0.2, 0.3));
  e.setVertex(1, makeVertex(1, 1., 0.5, 0.2));
  e.setMeasurement(g2o::Vector3::Zero());
  EXPECT_EQ(e.jacobian(0).size(), 0);
  e.linearizeOplus();
  EXPECT_TRUE(e.jacobian(0).isApprox(-g2o::MatrixX::Identity(3, 3)));
  e.releaseJacobians();
  e.computeJacobians();
  EXPECT_TRUE(e.jacobian(1).isApprox(g2o::MatrixX::Identity(3, 3)));
}

TEST(EdgeJacobians, OptimizeReleasesJacobians) {
  using Solver = g2o::LinearSolverEigen<g2o::BlockSolverX::PoseMatrixType>;
  auto run = [](bool computeBefore) {
    auto v0 = makeVertex(0, 0., 0., 0.);
    auto v1 = makeVertex(1, 0.5, 0.5, 0.5);
    v0->setFixed(true);
    auto e = makeEdge(v0, v1);
    {
      g2o::SparseOptimizer optimizer;
      optimizer.setAlgorithm(
          std::make_shared<g2o::OptimizationAlgorithmGaussNewton>(
              std::make_unique<g2o::BlockSolverX>(std::make_unique<Solver>())));
      optimizer.addVertex(v0);
      optimizer.addVertex(v1);
      optimizer.addEdge(e);
      if (computeBefore) e->computeJacobians();
      optimizer.initializeOptimization();
      EXPECT_EQ(optimizer.optimize(3), 3);
      EXPECT_EQ(e->jacobian(0).size(), 0);
      EXPECT_EQ(e->jacobian(1).size(), 0);
      e->computeJacobians();
      EXPECT_EQ(e->jacobian(1).rows(), 3);
    }
    // the edge outlives the graph
    EXPECT_EQ(e->jacobian(1).rows(), 3);
    e->computeJacobians();
    EXPECT_EQ(e->jacobian(0).rows(), 3);
    return v1->estimate().toVector();
  };
  const g2o::Vector3 estimate = run(false);
  EXPECT_EQ(estimate, run(true));
  EXPECT_TRUE(estimate.isApprox(g2o::Vector3(1., 0., 0.1), 1e-6));
}
