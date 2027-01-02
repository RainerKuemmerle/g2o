// g2o - General Graph Optimization
// All rights reserved.

#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "unit_test/test_helper/evaluate_consistency.h"

#include "g2o/core/auto_differentiation.h"
#include "g2o/core/base_binary_edge.h"
#include "g2o/core/base_variable_sized_edge.h"
#include "g2o/core/block_solver.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/hyper_graph_action.h"
#include "g2o/core/optimization_algorithm_dogleg.h"
#include "g2o/core/optimization_algorithm_gauss_newton.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/core/sparse_optimizer_terminate_action.h"
#include "g2o/solvers/eigen/linear_solver_eigen.h"
#include "g2o/types/slam2d/edge_se2.h"
#include "g2o/types/slam2d/vertex_se2.h"

#ifdef G2O_OPENMP  // defined by the headers of g2o
#include <atomic>
#include <chrono>
#include <future>
#include <thread>
#endif

using g2o::internal::expectConsistentEvaluationForFixed;

namespace {

//! numeric Jacobians
class NumericEdge : public g2o::BaseBinaryEdge<3, g2o::Vector3, g2o::VertexSE2,
                                               g2o::VertexSE2> {
 public:
  bool evaluate(bool /*withJacobians*/) override {
    error_ = vertexXnRaw<1>()->estimate().toVector() -
             vertexXnRaw<0>()->estimate().toVector() - measurement_;
    return false;
  }
};

#ifdef G2O_OPENMP
class CoordinatedEdge : public NumericEdge {
 public:
  bool evaluate(bool withJacobians) override {
    const bool result = NumericEdge::evaluate(withJacobians);
    if (entered) {
      ++*entered;
      while (wait && *wait) std::this_thread::yield();
    }
    return result;
  }

  std::atomic<int>* entered = nullptr;
  std::atomic<bool>* wait = nullptr;
};

template <typename Predicate>
bool waitFor(Predicate predicate) {
  const auto deadline =
      std::chrono::steady_clock::now() + std::chrono::seconds(10);
  while (!predicate() && std::chrono::steady_clock::now() < deadline) {
    std::this_thread::yield();
  }
  return predicate();
}
#endif

//! evaluates itself again, which must not wait for its own locks
template <typename Base>
class NumericWithinEvaluate : public Base {
 public:
  bool evaluate(bool withJacobians) override {
    Base::evaluate(false);
    if (!withJacobians) return true;
    this->computeError();
    this->computeNumericJacobians();
    return true;
  }
};

class NumericVariableEdge : public g2o::BaseVariableSizedEdge<3, g2o::Vector3> {
 public:
  bool evaluate(bool /*withJacobians*/) override {
    error_ = -measurement_;
    for (const auto& v : vertices_)
      error_ +=
          static_cast<const g2o::VertexSE2*>(v.get())->estimate().toVector();
    return false;
  }
};

class AutoDiffEdge : public g2o::BaseBinaryEdge<3, g2o::Vector3, g2o::VertexSE2,
                                                g2o::VertexSE2> {
 public:
  template <typename T>
  bool operator()(const T* a, const T* b, T* error) const {
    for (int i = 0; i < 3; ++i)
      error[i] = a[i] * b[i] - T(measurement_[i]) / (a[i] + T(10.));
    return true;
  }
  G2O_MAKE_AUTO_AD_FUNCTIONS_BY_GET
};

//! writes the error, but reports a failure of the differentiation
class FailingAutoDiffEdge
    : public g2o::BaseBinaryEdge<3, g2o::Vector3, g2o::VertexSE2,
                                 g2o::VertexSE2> {
 public:
  template <typename T>
  bool operator()(const T* a, const T* b, T* error) const {
    for (int i = 0; i < 3; ++i) error[i] = b[i] - a[i] - T(measurement_[i]);
    return false;
  }
  G2O_MAKE_AUTO_AD_FUNCTIONS_BY_GET
};

//! a derived class overrides the single function of an edge
template <typename Base>
class Doubled : public Base {
 public:
  bool evaluate(bool withJacobians) override {
    const bool analytic = Base::evaluate(withJacobians);
    this->error_ *= 2.;
    if (withJacobians && analytic) {
      this->jacobianOplusXi_ *= 2.;
      this->jacobianOplusXj_ *= 2.;
    }
    return analytic;
  }
};

//! a derived class changes the error and does not have Jacobians for it
class OnlyErrorOfSE2 : public g2o::EdgeSE2 {
 public:
  bool evaluate(bool /*withJacobians*/) override {
    g2o::EdgeSE2::evaluate(false);
    error_ *= 2.;
    return false;
  }
};

//! throws in the given call of evaluate(false)
template <typename Base>
class Throwing : public Base {
 public:
  bool evaluate(bool /*withJacobians*/) override {
    if (countdown-- == 0) throw std::runtime_error("evaluate");
    Base::evaluate(false);
    return false;
  }
  int countdown = -1;
};

std::shared_ptr<g2o::VertexSE2> makeVertex(int id) {
  auto v = std::make_shared<g2o::VertexSE2>();
  v->setId(id);
  const g2o::Vector3 estimate = g2o::Vector3::Random();
  v->setEstimate(g2o::SE2(estimate));
  return v;
}

template <typename EdgeType>
std::shared_ptr<EdgeType> makeEdge() {
  auto e = std::make_shared<EdgeType>();
  e->setVertex(0, makeVertex(0));
  e->setVertex(1, makeVertex(1));
  return e;
}

template <typename EdgeType>
std::shared_ptr<EdgeType> makeVariableEdge() {
  auto e = std::make_shared<EdgeType>();
  e->resize(3);
  for (int i = 0; i < 3; ++i) e->setVertex(i, makeVertex(i));
  return e;
}

//! the estimates are restored after an exception in any of the evaluations
template <typename EdgeType>
void expectRestoredOnException(EdgeType& e) {
  g2o::JacobianWorkspace workspace;
  workspace.updateSize(e);
  workspace.allocate();
  e.countdown = -1;
  e.computeError();
  const g2o::Vector3 error = e.error();

  const auto state = [&e]() {
    std::vector<double> result;
    for (const auto& it : e.vertices()) {
      const auto* v = static_cast<const g2o::VertexSE2*>(it.get());
      const g2o::Vector3 estimate = v->estimate().toVector();
      result.insert(result.end(), estimate.data(), estimate.data() + 3);
      result.push_back(v->stackSize());
    }
    return result;
  };
  const std::vector<double> before = state();
  // two evaluations for each dimension of each vertex
  const int evaluations = 6 * static_cast<int>(e.vertices().size());
  for (int n = 0; n < evaluations; ++n) {
    SCOPED_TRACE(n);
    e.countdown = n;
    EXPECT_THROW(e.computeNumericJacobians(), std::runtime_error);
    EXPECT_EQ(state(), before);
    EXPECT_EQ(e.error(), error);
    e.countdown = n + 1;  // the first call is the one with Jacobians
    EXPECT_THROW(e.linearizeAndConstructQuadraticForm(workspace),
                 std::runtime_error);
    EXPECT_EQ(state(), before);
  }
}

}  // namespace

TEST(Evaluate, NumericJacobian) {
  auto e = makeEdge<NumericEdge>();
  e->setMeasurement(g2o::Vector3::Random());
  expectConsistentEvaluationForFixed(*e, false);
  e->computeJacobians();
  EXPECT_TRUE(e->jacobian(0).isApprox(-g2o::MatrixX::Identity(3, 3), 1e-5));
  EXPECT_TRUE(e->jacobian(1).isApprox(g2o::MatrixX::Identity(3, 3), 1e-5));
}

TEST(Evaluate, NumericJacobianVariableSized) {
  auto e = makeVariableEdge<NumericVariableEdge>();
  e->setMeasurement(g2o::Vector3::Random());
  expectConsistentEvaluationForFixed(*e, false);
}

TEST(Evaluate, NumericJacobianWithinEvaluate) {
  auto e = makeEdge<NumericWithinEvaluate<NumericEdge>>();
  e->setMeasurement(g2o::Vector3::Random());
  e->computeJacobians();
  EXPECT_TRUE(e->jacobian(0).isApprox(-g2o::MatrixX::Identity(3, 3), 1e-5));
  EXPECT_TRUE(e->jacobian(1).isApprox(g2o::MatrixX::Identity(3, 3), 1e-5));

  auto variable =
      makeVariableEdge<NumericWithinEvaluate<NumericVariableEdge>>();
  variable->setMeasurement(g2o::Vector3::Random());
  variable->computeJacobians();
  EXPECT_TRUE(
      variable->jacobian(2).isApprox(g2o::MatrixX::Identity(3, 3), 1e-5));
}

#ifdef G2O_OPENMP
TEST(Evaluate, VertexLockBlocksReadersDuringNumericJacobian) {
  auto shared = makeVertex(0);
  auto writer = makeEdge<CoordinatedEdge>();
  auto reader = makeEdge<CoordinatedEdge>();
  writer->setVertex(0, shared);
  reader->setVertex(0, shared);

  std::atomic<int> writerEntered{0};
  std::atomic<bool> writerWait{true};
  writer->entered = &writerEntered;
  writer->wait = &writerWait;

  std::atomic<int> readerEntered{0};
  reader->entered = &readerEntered;

  auto numeric = std::async(std::launch::async,
                            [&writer] { writer->computeNumericJacobians(); });
  const bool writerPaused = waitFor([&writerEntered] {
    return writerEntered.load(std::memory_order_relaxed) > 0;
  });
  auto observation =
      std::async(std::launch::async, [&reader] { reader->computeError(); });
  const bool observationBlocked =
      observation.wait_for(std::chrono::milliseconds(50)) ==
      std::future_status::timeout;

  writerWait = false;
  numeric.get();
  observation.get();

  EXPECT_TRUE(writerPaused);
  EXPECT_TRUE(observationBlocked);
  EXPECT_EQ(readerEntered, 1);
}

TEST(Evaluate, VertexLockAllowsConcurrentReaders) {
  auto shared = makeVertex(0);
  auto first = makeEdge<CoordinatedEdge>();
  auto second = makeEdge<CoordinatedEdge>();
  first->setVertex(0, shared);
  second->setVertex(0, shared);

  std::atomic<int> entered{0};
  std::atomic<bool> wait{true};
  first->entered = second->entered = &entered;
  first->wait = second->wait = &wait;

  auto firstRead =
      std::async(std::launch::async, [&first] { first->computeError(); });
  auto secondRead =
      std::async(std::launch::async, [&second] { second->computeError(); });
  const bool concurrent = waitFor(
      [&entered] { return entered.load(std::memory_order_relaxed) == 2; });

  wait = false;
  firstRead.get();
  secondRead.get();

  EXPECT_TRUE(concurrent);
}

TEST(Evaluate, VertexLockIgnoresFixedVertices) {
  auto shared = makeVertex(0);
  shared->setFixed(true);
  auto first = makeEdge<CoordinatedEdge>();
  auto second = makeEdge<CoordinatedEdge>();
  first->setVertex(0, shared);
  second->setVertex(0, shared);

  std::atomic<int> firstEntered{0};
  std::atomic<int> secondEntered{0};
  std::atomic<bool> wait{true};
  first->entered = &firstEntered;
  second->entered = &secondEntered;
  first->wait = second->wait = &wait;

  auto firstNumeric = std::async(
      std::launch::async, [&first] { first->computeNumericJacobians(); });
  auto secondNumeric = std::async(
      std::launch::async, [&second] { second->computeNumericJacobians(); });
  const bool concurrent = waitFor([&firstEntered, &secondEntered] {
    return firstEntered == 1 && secondEntered == 1;
  });

  wait = false;
  firstNumeric.get();
  secondNumeric.get();

  EXPECT_TRUE(concurrent);
}

TEST(Evaluate, LinearizeConnectedEdgesInParallel) {
  auto v0 = makeVertex(0);
  auto v1 = makeVertex(1);
  // returns how often the error was computed from a shifted estimate
  const auto linearize = [&v0, &v1](bool swapVertices) {
    NumericEdge e;
    e.setMeasurement(g2o::Vector3::Zero());
    e.setVertex(0, swapVertices ? v1 : v0);
    e.setVertex(1, swapVertices ? v0 : v1);
    e.computeError();
    const g2o::Vector3 expected = e.error();
    int wrong = 0;
    for (int i = 0; i < 5000; ++i) {
      e.computeJacobians();
      if (e.error() != expected) ++wrong;
      e.computeError();
      if (e.error() != expected) ++wrong;
    }
    return wrong;
  };
  auto first = std::async(std::launch::async, linearize, false);
  auto second = std::async(std::launch::async, linearize, true);
  EXPECT_EQ(first.get(), 0);
  EXPECT_EQ(second.get(), 0);
}

namespace {

//! two edges connecting the same vertices in opposite order share a block
template <typename EdgeType>
void expectSumInSharedHessianBlock() {
  constexpr int kIterations = 100000;
  auto v0 = makeVertex(0);
  auto v1 = makeVertex(1);
  g2o::Matrix3 h0 = g2o::Matrix3::Zero();
  g2o::Matrix3 h1 = g2o::Matrix3::Zero();
  g2o::Matrix3 h01 = g2o::Matrix3::Zero();
  v0->mapHessianMemory(h0.data());
  v1->mapHessianMemory(h1.data());

  const auto construct = [&](bool swapVertices) {
    EdgeType e;
    e.resize(2);
    e.setVertex(0, swapVertices ? v1 : v0);
    e.setVertex(1, swapVertices ? v0 : v1);
    e.setInformation(g2o::Matrix3::Identity());
    g2o::MatrixX jacobian = g2o::MatrixX::Identity(3, 3);
    e.setJacobian(0, jacobian);
    e.setJacobian(1, jacobian);
    g2o::Vector3::MapType(e.errorData()).setZero();
    e.mapHessianMemory(h01.data(), 0, 1, swapVertices);
    for (int i = 0; i < kIterations; ++i) e.constructQuadraticForm();
  };
  auto first = std::async(std::launch::async, construct, false);
  auto second = std::async(std::launch::async, construct, true);
  first.get();
  second.get();

  const g2o::Matrix3 expected = 2. * kIterations * g2o::Matrix3::Identity();
  EXPECT_EQ(h0, expected);
  EXPECT_EQ(h1, expected);
  EXPECT_EQ(h01, expected);
}

}  // namespace

TEST(Evaluate, ConstructSharedHessianBlockInParallel) {
  expectSumInSharedHessianBlock<NumericEdge>();
  expectSumInSharedHessianBlock<NumericVariableEdge>();
}
#endif

TEST(Evaluate, ErrorIsValidAfterLinearization) {
  auto e = makeEdge<NumericEdge>();
  e->setMeasurement(g2o::Vector3::Random());
  e->computeError();
  const g2o::Vector3 expected = e->error();
  g2o::Vector3::MapType(e->errorData()).setConstant(42.);
  e->computeJacobians();
  EXPECT_EQ(e->error(), expected);
}

TEST(Evaluate, AutoDiff) {
  auto e = makeEdge<AutoDiffEdge>();
  for (int k = 0; k < 100; ++k) {
    e->setVertex(0, makeVertex(0));
    e->setVertex(1, makeVertex(1));
    e->setMeasurement(g2o::Vector3::Random());
    expectConsistentEvaluationForFixed(*e, true, 1e-12);
  }
}

TEST(Evaluate, DerivedEdges) {
  auto doubled = makeEdge<Doubled<g2o::EdgeSE2>>();
  doubled->setMeasurement(g2o::SE2(1., 0.2, 0.3));
  expectConsistentEvaluationForFixed(*doubled, true);

  auto doubledAd = makeEdge<Doubled<AutoDiffEdge>>();
  doubledAd->setMeasurement(g2o::Vector3(1., 0.2, 0.3));
  expectConsistentEvaluationForFixed(*doubledAd, true, 1e-12);

  auto onlyError = makeEdge<OnlyErrorOfSE2>();
  onlyError->setMeasurement(g2o::SE2(1., 0.2, 0.3));
  expectConsistentEvaluationForFixed(*onlyError, false);
}

TEST(Evaluate, ExceptionWhileDifferentiating) {
  auto e = makeEdge<Throwing<g2o::EdgeSE2>>();
  e->setMeasurement(g2o::SE2(1., 0.2, 0.3));
  expectRestoredOnException(*e);
  auto variable = makeVariableEdge<Throwing<NumericVariableEdge>>();
  variable->setMeasurement(g2o::Vector3::Random());
  expectRestoredOnException(*variable);
}

#ifdef NDEBUG  // a failure of the differentiation asserts in debug builds
TEST(Evaluate, AutoDiffFails) {
  auto e = makeEdge<FailingAutoDiffEdge>();
  e->setMeasurement(g2o::Vector3::Random());
  e->computeError();
  const g2o::Vector3 expected = e->error();
  g2o::Vector3::MapType(e->errorData()).setConstant(42.);
  e->computeJacobians();
  EXPECT_EQ(e->error(), expected);
  EXPECT_TRUE(e->jacobian(0).isZero());
  EXPECT_TRUE(e->jacobian(1).isZero());
}
#endif

namespace {

//! EdgeSE2 with numeric Jacobians
class NumericEdgeSE2 : public g2o::EdgeSE2 {
 public:
  bool evaluate(bool /*withJacobians*/) override {
    g2o::EdgeSE2::evaluate(false);
    return false;
  }
};

class CountingAction : public g2o::HyperGraphAction {
 public:
  bool operator()(const g2o::HyperGraph& /*graph*/,
                  Parameters& /*parameters*/) override {
    ++calls;
    return true;
  }
  int calls = 0;
};

enum class Algorithm { kGaussNewton, kLevenberg, kDogleg };

std::unique_ptr<g2o::OptimizationAlgorithm> makeAlgorithm(Algorithm algorithm) {
  using SlamBlockSolver = g2o::BlockSolverPL<3, 2>;
  auto solver = std::make_unique<SlamBlockSolver>(
      std::make_unique<
          g2o::LinearSolverEigen<SlamBlockSolver::PoseMatrixType>>());
  switch (algorithm) {
    case Algorithm::kGaussNewton:
      return std::make_unique<g2o::OptimizationAlgorithmGaussNewton>(
          std::move(solver));
    case Algorithm::kLevenberg:
      return std::make_unique<g2o::OptimizationAlgorithmLevenberg>(
          std::move(solver));
    default:
      return std::make_unique<g2o::OptimizationAlgorithmDogleg>(
          std::move(solver));
  }
}

//! a noisy ring of poses
template <typename EdgeType>
void buildRing(g2o::SparseOptimizer& optimizer) {
  constexpr int kPoses = 20;
  constexpr double kStep = 2. * M_PI / kPoses;
  g2o::SE2 pose;
  const g2o::SE2 motion(1., 0., kStep);
  for (int i = 0; i < kPoses; ++i) {
    auto v = std::make_shared<g2o::VertexSE2>();
    v->setId(i);
    v->setEstimate(pose * g2o::SE2(0.3 * std::sin(i), 0.2 * std::cos(i),
                                   0.2 * std::sin(2. * i)));
    v->setFixed(i == 0);
    optimizer.addVertex(v);
    pose = pose * motion;
  }
  for (int i = 0; i < kPoses; ++i) {
    auto e = std::make_shared<EdgeType>();
    e->setVertex(0, optimizer.vertex(i));
    e->setVertex(1, optimizer.vertex((i + 1) % kPoses));
    e->setMeasurement(motion * g2o::SE2(0.02 * std::cos(3. * i), 0.01, 0.));
    e->setInformation(g2o::Matrix3::Identity());
    optimizer.addEdge(e);
  }
}

template <typename EdgeType>
std::vector<double> chi2Sequence(Algorithm algorithm) {
  g2o::SparseOptimizer optimizer;
  optimizer.setAlgorithm(makeAlgorithm(algorithm));
  buildRing<EdgeType>(optimizer);
  optimizer.initializeOptimization();
  std::vector<double> result;
  for (int i = 0; i < 6; ++i) {
    optimizer.optimize(1);
    optimizer.computeActiveErrors();
    result.push_back(optimizer.activeChi2());
  }
  return result;
}

}  // namespace

TEST(Evaluate, SameChi2AsNumericJacobians) {
  for (const Algorithm algorithm :
       {Algorithm::kGaussNewton, Algorithm::kLevenberg, Algorithm::kDogleg}) {
    const std::vector<double> analytic = chi2Sequence<g2o::EdgeSE2>(algorithm);
    const std::vector<double> numeric = chi2Sequence<NumericEdgeSE2>(algorithm);
    ASSERT_EQ(analytic.size(), numeric.size());
    for (size_t i = 0; i < analytic.size(); ++i)
      EXPECT_NEAR(analytic[i], numeric[i], 1e-5 * (1. + numeric[i]));
    EXPECT_LT(analytic.back(), analytic.front() + 1e-9);
  }
}

TEST(Evaluate, ComputeErrorActionRuns) {
  for (const Algorithm algorithm :
       {Algorithm::kGaussNewton, Algorithm::kLevenberg, Algorithm::kDogleg}) {
    g2o::SparseOptimizer optimizer;
    optimizer.setAlgorithm(makeAlgorithm(algorithm));
    buildRing<g2o::EdgeSE2>(optimizer);
    auto action = std::make_shared<CountingAction>();
    optimizer.addComputeErrorAction(action);
    optimizer.initializeOptimization();
    ASSERT_EQ(optimizer.optimize(1), 1);
    // at least once before building the system
    EXPECT_GE(action->calls, 1);
  }
}

namespace {

class CountingEdgeSE2 : public g2o::EdgeSE2 {
 public:
  bool evaluate(bool withJacobians) override {
    ++calls;
    return g2o::EdgeSE2::evaluate(withJacobians);
  }
  int calls = 0;
};

/**
 * Checks the errors which are considered up to date and moves the estimates
 * afterwards.
 */
class PerturbingAction : public g2o::HyperGraphAction {
 public:
  explicit PerturbingAction(g2o::SparseOptimizer& optimizer)
      : optimizer_(optimizer) {}
  bool operator()(const g2o::HyperGraph& /*graph*/,
                  Parameters& parameters) override {
    if (static_cast<ParametersIteration&>(parameters).iteration < 0)
      return true;
    optimizer_.computeActiveErrorsIfOutdated();
    const double cached = optimizer_.activeChi2();
    optimizer_.computeActiveErrors();
    EXPECT_DOUBLE_EQ(cached, optimizer_.activeChi2());
    auto* v = static_cast<g2o::VertexSE2*>(optimizer_.vertex(3).get());
    v->setEstimate(v->estimate() * g2o::SE2(0.1, 0., 0.));
    ++calls;
    return true;
  }
  int calls = 0;

 private:
  g2o::SparseOptimizer& optimizer_;
};

}  // namespace

TEST(ActiveErrors, ActionChangingTheEstimates) {
  for (const Algorithm algorithm :
       {Algorithm::kGaussNewton, Algorithm::kLevenberg, Algorithm::kDogleg}) {
    g2o::SparseOptimizer optimizer;
    optimizer.setAlgorithm(makeAlgorithm(algorithm));
    buildRing<g2o::EdgeSE2>(optimizer);
    // two instances, whichever runs second would see outdated errors
    auto first = std::make_shared<PerturbingAction>(optimizer);
    auto second = std::make_shared<PerturbingAction>(optimizer);
    optimizer.addPostIterationAction(first);
    optimizer.addPostIterationAction(second);
    optimizer.initializeOptimization();
    ASSERT_GT(optimizer.optimize(3), 0);
    EXPECT_GT(first->calls, 0);
    EXPECT_GT(second->calls, 0);
  }
}

TEST(ActiveErrors, TerminateActionDoesNotComputeThemAgain) {
  g2o::SparseOptimizer optimizer;
  optimizer.setAlgorithm(makeAlgorithm(Algorithm::kLevenberg));
  buildRing<CountingEdgeSE2>(optimizer);
  auto action = std::make_shared<g2o::SparseOptimizerTerminateAction>();
  action->setGainThreshold(0.);
  optimizer.addPostIterationAction(action);
  optimizer.setComputeBatchStatistics(true);
  optimizer.initializeOptimization();
  auto edge = std::static_pointer_cast<CountingEdgeSE2>(
      optimizer.activeEdges().front());
  edge->calls = 0;
  const int iterations = optimizer.optimize(3);
  ASSERT_EQ(iterations, 3);
  int trials = 0;
  for (const auto& statistics : optimizer.batchStatistics())
    trials += statistics.levenbergIterations;
  ASSERT_EQ(trials, iterations) << "a step has been rejected";
  // once while building the system and once per trial
  EXPECT_EQ(edge->calls, 2 * iterations);
  const double chi2 = optimizer.batchStatistics().back().chi2;
  optimizer.computeActiveErrors();
  EXPECT_DOUBLE_EQ(chi2, optimizer.activeRobustChi2());
}
