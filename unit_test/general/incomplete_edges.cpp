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

#include <algorithm>
#include <memory>
#include <numeric>
#include <random>
#include <sstream>
#include <vector>

#include "gmock/gmock.h"
#include "gtest/gtest.h"
#include "unit_test/test_helper/allocate_optimizer.h"

#include "g2o/core/base_variable_sized_edge.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/estimate_propagator.h"
#include "g2o/core/hyper_dijkstra.h"
#include "g2o/core/hyper_graph.h"
#include "g2o/core/optimizable_graph.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/types/slam2d/edge_se2.h"
#include "g2o/types/slam2d/edge_se2_pointxy.h"
#include "g2o/types/slam2d/se2.h"
#include "g2o/types/slam2d/vertex_point_xy.h"
#include "g2o/types/slam2d/vertex_se2.h"

namespace {
//! a chain of poses, one marginalized landmark and an edge missing a vertex
class IncompleteEdge : public ::testing::Test {
 protected:
  static constexpr int kNumPoses = 4;

  void SetUp() override {
    optimizer_ = g2o::internal::createOptimizerForTests();
    for (int i = 0; i < kNumPoses; ++i) addPose(i);
    optimizer_->vertex(0)->setFixed(true);
    for (int i = 1; i < kNumPoses; ++i) addOdometry(i - 1, i);

    landmark_ = std::make_shared<g2o::VertexPointXY>();
    landmark_->setId(100);
    landmark_->setMarginalized(true);
    optimizer_->addVertex(landmark_);
    for (int i = 0; i < 2; ++i) addObservation(i);

    incomplete_ = addOdometry(0, 2);
    optimizer_->setEdgeVertex(incomplete_, 1, nullptr);
    incompleteObservation_ = addObservation(2);
    optimizer_->setEdgeVertex(incompleteObservation_, 0, nullptr);
  }

  void addPose(int id) {
    auto v = std::make_shared<g2o::VertexSE2>();
    v->setId(id);
    optimizer_->addVertex(v);
  }

  std::shared_ptr<g2o::EdgeSE2> addOdometry(int from, int to) {
    auto e = std::make_shared<g2o::EdgeSE2>();
    e->setVertex(0, optimizer_->vertex(from));
    e->setVertex(1, optimizer_->vertex(to));
    e->setMeasurement(g2o::SE2(1., 0., 0.));
    e->setInformation(g2o::Matrix3::Identity());
    EXPECT_TRUE(optimizer_->addEdge(e));
    return e;
  }

  std::shared_ptr<g2o::EdgeSE2PointXY> addObservation(int from) {
    auto e = std::make_shared<g2o::EdgeSE2PointXY>();
    e->setVertex(0, optimizer_->vertex(from));
    e->setVertex(1, landmark_);
    e->setMeasurement(g2o::Vector2(1., 1.));
    e->setInformation(g2o::Matrix2::Identity());
    EXPECT_TRUE(optimizer_->addEdge(e));
    return e;
  }

  std::unique_ptr<g2o::SparseOptimizer> optimizer_;
  std::shared_ptr<g2o::VertexPointXY> landmark_;
  std::shared_ptr<g2o::EdgeSE2> incomplete_;
  std::shared_ptr<g2o::EdgeSE2PointXY> incompleteObservation_;
};

class MultiEdge : public g2o::BaseVariableSizedEdge<1, double> {
 public:
  bool evaluate(bool /*withJacobians*/) override {
    error_.setZero();
    return false;
  }
};
}  // namespace

TEST_F(IncompleteEdge, VertexEdgeLookup) {
  const auto lookup = optimizer_->createVertexEdgeLookup();
  // the edge is still listed for the vertex it has
  const auto edges = lookup.lookup(0);
  ASSERT_TRUE(edges.second);
  EXPECT_THAT(
      edges.first->second,
      ::testing::Contains(
          std::static_pointer_cast<g2o::HyperGraph::Edge>(incomplete_)));
}

TEST_F(IncompleteEdge, Gauge) {
  EXPECT_FALSE(optimizer_->gaugeFreedom());
  optimizer_->vertex(0)->setFixed(false);
  EXPECT_TRUE(optimizer_->gaugeFreedom());
}

TEST_F(IncompleteEdge, OptimizeVertexSet) {
  g2o::HyperGraph::VertexSet vset;
  for (const auto& id_v : optimizer_->vertices()) vset.insert(id_v.second);
  ASSERT_TRUE(optimizer_->initializeOptimization(vset));
  EXPECT_EQ(optimizer_->activeEdges().size(), 5U);
  EXPECT_EQ(optimizer_->optimize(1), 1);
}

TEST_F(IncompleteEdge, OptimizeAndInitialGuess) {
  ASSERT_TRUE(optimizer_->initializeOptimization());
  EXPECT_EQ(optimizer_->activeEdges().size(), 5U);
  optimizer_->computeInitialGuess();
  // building the structure of the Schur complement visits the lookup
  EXPECT_EQ(optimizer_->optimize(1), 1);
}

TEST_F(IncompleteEdge, DijkstraAndPropagator) {
  g2o::HyperDijkstra dijkstra(*optimizer_);
  g2o::UniformCostFunction uniform;
  dijkstra.shortestPaths(optimizer_->vertex(0), uniform);
  EXPECT_EQ(dijkstra.visited().size(), optimizer_->vertices().size());

  ASSERT_TRUE(optimizer_->initializeOptimization());
  g2o::EstimatePropagator propagator(*optimizer_);
  g2o::EstimatePropagatorCost cost(*optimizer_);
  propagator.propagate(optimizer_->vertex(0), cost);
  EXPECT_GT(optimizer_->vertex(3)->hessianIndex(), -1);
}

TEST_F(IncompleteEdge, VerifyInformationMatrices) {
  g2o::Matrix3 information = g2o::Matrix3::Identity();
  information(0, 1) = 1.;
  incomplete_->setInformation(information);
  EXPECT_FALSE(optimizer_->verifyInformationMatrices(true));
}

TEST_F(IncompleteEdge, Save) {
  std::stringstream stream;
  EXPECT_TRUE(optimizer_->save(stream));
}

TEST_F(IncompleteEdge, UpdateInitialization) {
  landmark_->setMarginalized(false);  // online does not support Schur
  ASSERT_TRUE(optimizer_->initializeOptimization());
  ASSERT_EQ(optimizer_->optimize(1), 1);

  addPose(kNumPoses);
  auto added = addOdometry(kNumPoses - 1, kNumPoses);
  auto incomplete = addOdometry(1, kNumPoses);
  optimizer_->setEdgeVertex(incomplete, 0, nullptr);
  g2o::HyperGraph::VertexSet vset{optimizer_->vertex(kNumPoses)};
  g2o::HyperGraph::EdgeSet eset{added, incomplete};
  ASSERT_TRUE(optimizer_->updateInitialization(vset, eset));
  EXPECT_EQ(optimizer_->activeEdges().size(), 6U);
  EXPECT_EQ(optimizer_->optimize(1, true), 1);
}

TEST_F(IncompleteEdge, ConnectedComponents) {
  EXPECT_EQ(optimizer_->numConnectedComponents(), 1);
  addPose(10);
  EXPECT_EQ(optimizer_->numConnectedComponents(), 2);
  auto e = addOdometry(3, 10);
  EXPECT_EQ(optimizer_->numConnectedComponents(), 1);
  optimizer_->setEdgeVertex(e, 0, nullptr);
  EXPECT_EQ(optimizer_->numConnectedComponents(), 2);
}

// compare with a naive labelling on random graphs
TEST(ConnectedComponents, RandomGraphs) {
  std::mt19937 generator(42);  // NOLINT(bugprone-random-generator-seed)
  for (int graph = 0; graph < 50; ++graph) {
    g2o::SparseOptimizer optimizer;
    const int numVertices = std::uniform_int_distribution<>(1, 40)(generator);
    std::uniform_int_distribution<> vertexDist(0, numVertices - 1);
    for (int i = 0; i < numVertices; ++i) {
      auto v = std::make_shared<g2o::VertexPointXY>();
      v->setId(i);
      optimizer.addVertex(v);
    }
    std::vector<int> label(numVertices);
    std::iota(label.begin(), label.end(), 0);
    std::vector<std::vector<int>> groups;
    const int numEdges = std::uniform_int_distribution<>(0, 30)(generator);
    for (int i = 0; i < numEdges; ++i) {
      const int size = std::uniform_int_distribution<>(1, 4)(generator);
      auto e = std::make_shared<MultiEdge>();
      e->resize(size);
      std::vector<int> ids;
      for (int k = 0; k < size; ++k) {
        ids.push_back(vertexDist(generator));
        e->setVertex(k, optimizer.vertex(ids.back()));
      }
      e->setLevel(std::uniform_int_distribution<>(0, 1)(generator));
      if (!optimizer.addEdge(e)) continue;  // duplicate vertex
      if (std::uniform_int_distribution<>(0, 4)(generator) == 0)
        optimizer.setEdgeVertex(e, 0, nullptr);
      else if (e->level() == 0)
        groups.push_back(ids);
    }
    for (int i = 0; i < numVertices; ++i)
      for (const auto& ids : groups)
        for (const int a : ids)
          for (const int b : ids)
            label[a] = label[b] = std::min(label[a], label[b]);
    int expected = 0;
    for (int i = 0; i < numVertices; ++i) expected += label[i] == i ? 1 : 0;
    EXPECT_EQ(optimizer.numConnectedComponents(0), expected) << graph;
  }
}
