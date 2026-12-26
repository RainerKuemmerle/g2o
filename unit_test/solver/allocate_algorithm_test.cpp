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

// clang-format off
#include "g2o/config.h"
// clang-format on

#include "gmock/gmock.h"

#include "g2o/core/optimization_algorithm.h"
#include "g2o/core/optimization_algorithm_dogleg.h"
#include "g2o/core/optimization_algorithm_factory.h"
#include "g2o/core/solver.h"
#include "g2o/stuff/string_tools.h"

#if defined G2O_HAVE_CHOLMOD
G2O_USE_OPTIMIZATION_LIBRARY(cholmod);
#endif
#ifdef G2O_HAVE_CSPARSE
G2O_USE_OPTIMIZATION_LIBRARY(csparse);
#endif

G2O_USE_OPTIMIZATION_LIBRARY(eigen);
G2O_USE_OPTIMIZATION_LIBRARY(dense);
G2O_USE_OPTIMIZATION_LIBRARY(pcg);
G2O_USE_OPTIMIZATION_LIBRARY(structure_only);
G2O_USE_OPTIMIZATION_LIBRARY(slam2d_linear);

namespace {
//! a solver which is not a block solver
class NoBlockSolver : public g2o::Solver {
 public:
  bool init(g2o::SparseOptimizer*, bool) override { return false; }
  bool buildStructure(bool) override { return false; }
  bool updateStructure(const g2o::HyperGraph::VertexContainer&,
                       const g2o::HyperGraph::EdgeSet&) override {
    return false;
  }
  bool buildSystem() override { return false; }
  bool solve() override { return false; }
  bool computeMarginals(g2o::SparseBlockMatrix<g2o::MatrixX>&,
                        const std::vector<std::pair<int, int>>&) override {
    return false;
  }
  bool setLambda(double, bool) override { return false; }
  void restoreDiagonal() override {}
  bool schur() override { return false; }
  void setSchur(bool) override {}
  void setWriteDebug(bool) override {}
  [[nodiscard]] bool writeDebug() const override { return false; }
  [[nodiscard]] bool saveHessian(const std::string&) const override {
    return false;
  }
};
}  // namespace

TEST(Dogleg, RequiresBlockSolver) {
  // MSVC parses OptimizationAlgorithmDogleg(...) as a declaration
  EXPECT_THROW(
      g2o::OptimizationAlgorithmDogleg algorithm{
          std::make_unique<NoBlockSolver>()},
      std::invalid_argument);
  EXPECT_THROW(g2o::OptimizationAlgorithmDogleg algorithm{nullptr},
               std::invalid_argument);
}

TEST(AlgorithmFactory, ContainsBasicSolvers) {
  g2o::OptimizationAlgorithmFactory& factory =
      g2o::OptimizationAlgorithmFactory::instance();

  // collect all names
  std::set<std::string> names;
  for (const auto& creator : factory.creatorList()) {
    names.insert(creator->property().name);
  }

  const std::vector<std::string> basicSolvers = {"gn_var", "lm_var", "dl_var"};
  ASSERT_THAT(names, testing::IsSupersetOf(basicSolvers));
}

TEST(AlgorithmFactory, AllocatingSolver) {
  g2o::OptimizationAlgorithmFactory& factory =
      g2o::OptimizationAlgorithmFactory::instance();

  for (const auto& creator : factory.creatorList()) {
    g2o::OptimizationAlgorithmProperty solverProperty;
    const std::string& name = creator->property().name;

    auto algo = factory.construct(name, solverProperty);
    ASSERT_NE(nullptr, algo) << "Cannot allocate solver " << name;
  }
}

TEST(AlgorithmFactory, AllocatingInvalidReturnsNull) {
  g2o::OptimizationAlgorithmFactory& factory =
      g2o::OptimizationAlgorithmFactory::instance();

  const std::string name("xyz_supper_solver");
  g2o::OptimizationAlgorithmProperty solverProperty;
  auto algo = factory.construct(name, solverProperty);
  ASSERT_EQ(nullptr, algo) << "Allocated a solver " << name;
}

TEST(AlgorithmFactory, PrintSolverProperties) {
  g2o::OptimizationAlgorithmFactory& factory =
      g2o::OptimizationAlgorithmFactory::instance();

  const std::string name("gn_var");
  g2o::OptimizationAlgorithmProperty solverProperty;
  auto algo = factory.construct(name, solverProperty);
  ASSERT_NE(nullptr, algo) << "Did not manager to allocate solver " << name;

  std::stringstream solverPropertyStream;
  algo->printProperties(solverPropertyStream);
  ASSERT_FALSE(solverPropertyStream.str().empty());
}

TEST(AlgorithmFactory, ListsAllSolvers) {
  g2o::OptimizationAlgorithmFactory& factory =
      g2o::OptimizationAlgorithmFactory::instance();

  // collect all names
  std::set<std::string> names;
  for (const auto& creator : factory.creatorList()) {
    names.insert(creator->property().name);
  }

  std::stringstream listSolverOutput;
  factory.listSolvers(listSolverOutput);

  // read back the output
  std::set<std::string> solversOnOutput;
  std::stringstream line;
  while (g2o::readLine(listSolverOutput, line) != -1) {
    std::string token;
    line >> token;
    if (!token.empty()) solversOnOutput.insert(token);
  }
  ASSERT_THAT(solversOnOutput, testing::ElementsAreArray(names));
}
