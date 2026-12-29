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
#include <cstddef>
#include <cstdint>
#include <memory>
#include <numeric>
#include <optional>
#include <sstream>
#include <string>
#include <unordered_set>
#include <utility>
#include <vector>

#include "gmock/gmock.h"
#include "gtest/gtest.h"
#include "unit_test/test_helper/allocate_optimizer.h"
#include "unit_test/test_helper/eigen_matcher.h"

#include "g2o/config.h"
#include "g2o/core/abstract_graph.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/estimate_propagator.h"
#include "g2o/core/factory.h"
#include "g2o/core/hyper_dijkstra.h"
#include "g2o/core/hyper_graph.h"
#include "g2o/core/io/io_g2o.h"
#include "g2o/core/jacobian_workspace.h"
#include "g2o/core/optimizable_graph.h"
#include "g2o/core/optimization_algorithm_property.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/stuff/string_tools.h"
#include "g2o/types/slam2d/edge_se2.h"
#include "g2o/types/slam2d/edge_se2_lotsofxy.h"
#include "g2o/types/slam2d/edge_se2_pointxy.h"
#include "g2o/types/slam2d/edge_se2_pointxy_offset.h"
#include "g2o/types/slam2d/edge_se2_prior.h"
#include "g2o/types/slam2d/parameter_se2_offset.h"
#include "g2o/types/slam2d/vertex_point_xy.h"
#include "g2o/types/slam2d/vertex_se2.h"
#include "g2o/types/slam3d/edge_se3_pointxyz.h"
#include "g2o/types/slam3d/vertex_pointxyz.h"
#include "g2o/types/slam3d/vertex_se3.h"

using g2o::internal::print_wrap;
using namespace testing;  // NOLINT

G2O_USE_TYPE_GROUP(slam2d);  // NOLINT

namespace {
class JacobianWorkspaceTestAdapter : public g2o::JacobianWorkspace {
 public:
  [[nodiscard]] WorkspaceVector& workspace() { return workspace_; }
  [[nodiscard]] int maxNumVertices() const { return maxNumVertices_; }
  [[nodiscard]] int maxDimension() const { return maxDimension_; }
};
}  // namespace

TEST(General, InitMultiThreading) {
  bool init = false;
  EXPECT_NO_THROW({ init = g2o::OptimizableGraph::initMultiThreading(); });
  EXPECT_TRUE(init);
}

TEST(General, BinaryEdgeConstructor) {
  g2o::EdgeSE2 e2;
  ASSERT_THAT(e2.vertices(), SizeIs(2));
  ASSERT_EQ(nullptr, e2.vertices()[0]);
  ASSERT_EQ(nullptr, e2.vertices()[1]);
}

TEST(General, GraphElemBitset) {
  g2o::HyperGraph::GraphElemBitset elemParamBitset;
  elemParamBitset[g2o::HyperGraph::kHgetParameter] = true;

  const g2o::HyperGraph::GraphElemBitset elemParamFromInt(
      1 << g2o::HyperGraph::kHgetParameter);

  EXPECT_EQ(elemParamBitset, elemParamFromInt);
}

TEST(General, GraphAddVertex) {
  auto optimizer = g2o::internal::createOptimizerForTests();

  auto v1 = std::make_shared<g2o::VertexSE2>();
  v1->setId(0);
  ASSERT_TRUE(optimizer->addVertex(v1));
  ASSERT_EQ(size_t(1), optimizer->vertices().size());
  ASSERT_FALSE(optimizer->addVertex(v1));
  ASSERT_EQ(size_t(1), optimizer->vertices().size());

  auto v1_from_optimizer = optimizer->vertex(0);
  ASSERT_EQ(v1.get(), v1_from_optimizer.get());

  {
    auto v2 = std::make_shared<g2o::VertexSE2>();
    v2->setId(0);
    ASSERT_FALSE(optimizer->addVertex(v2));
    ASSERT_EQ(size_t(1), optimizer->vertices().size());
  }

  // removing vertex
  const bool removed = optimizer->removeVertex(v1);
  ASSERT_TRUE(removed);
  ASSERT_THAT(optimizer->vertices(), testing::SizeIs(0));
}

TEST(General, GraphAddEdge) {
  auto optimizer = g2o::internal::createOptimizerForTests();

  auto v1 = std::make_shared<g2o::VertexSE2>();
  v1->setId(0);
  auto v2 = std::make_shared<g2o::VertexSE2>();
  v2->setId(1);

  ASSERT_TRUE(optimizer->addVertex(v1));
  ASSERT_TRUE(optimizer->addVertex(v2));

  auto e1 = std::make_shared<g2o::EdgeSE2>();
  e1->setVertex(0, v1);
  e1->setVertex(1, v2);
  ASSERT_TRUE(optimizer->addEdge(e1));
  ASSERT_FALSE(optimizer->addEdge(e1));
  ASSERT_EQ(size_t(1), optimizer->edges().size());

  auto e2 = std::make_shared<g2o::EdgeSE2>();
  ASSERT_FALSE(optimizer->addEdge(e2))
      << "Adding edge with unset vertices was possible";
  ASSERT_EQ(size_t(1), optimizer->edges().size());

  auto e3 = std::make_shared<g2o::EdgeSE2>();
  e3->setVertex(0, v1);
  e3->setVertex(1, v1);
  ASSERT_FALSE(optimizer->addEdge(e3))
      << "Adding binary edge with same vertices was possible";
  ASSERT_EQ(size_t(1), optimizer->edges().size());

  const bool removed = optimizer->removeEdge(e1);
  ASSERT_TRUE(removed);
  ASSERT_TRUE(optimizer->edges().empty());
}

TEST(General, GraphPrintSummary) {
  auto optimizer = g2o::internal::createOptimizerForTests();

  auto v0 = std::make_shared<g2o::VertexSE2>();
  v0->setId(0);
  auto v1 = std::make_shared<g2o::VertexSE2>();
  v1->setId(1);

  ASSERT_TRUE(optimizer->addVertex(v0));
  ASSERT_TRUE(optimizer->addVertex(v1));

  auto e0 = std::make_shared<g2o::EdgeSE2>();
  e0->setVertex(0, v0);
  e0->setVertex(1, v1);
  e0->setLevel(0);
  ASSERT_TRUE(optimizer->addEdge(e0));

  std::ostringstream os;
  optimizer->printGraphSummary(os);
  const std::string summary = os.str();

  EXPECT_NE(summary.find("vertices: 2"), std::string::npos);
  EXPECT_NE(summary.find("edges: 1"), std::string::npos);
  EXPECT_NE(summary.find("levels: 1"), std::string::npos);
  EXPECT_NE(summary.find("connected_components: 1"), std::string::npos);
}

TEST(General, GraphConnectedComponents) {
  auto optimizer = g2o::internal::createOptimizerForTests();

  auto v0 = std::make_shared<g2o::VertexSE2>();
  v0->setId(0);
  auto v1 = std::make_shared<g2o::VertexSE2>();
  v1->setId(1);
  auto v2 = std::make_shared<g2o::VertexSE2>();
  v2->setId(2);

  ASSERT_TRUE(optimizer->addVertex(v0));
  ASSERT_TRUE(optimizer->addVertex(v1));
  ASSERT_TRUE(optimizer->addVertex(v2));

  auto e01 = std::make_shared<g2o::EdgeSE2>();
  e01->setVertex(0, v0);
  e01->setVertex(1, v1);
  e01->setLevel(0);
  ASSERT_TRUE(optimizer->addEdge(e01));

  auto e12 = std::make_shared<g2o::EdgeSE2>();
  e12->setVertex(0, v1);
  e12->setVertex(1, v2);
  e12->setLevel(1);
  ASSERT_TRUE(optimizer->addEdge(e12));

  EXPECT_FALSE(optimizer->isConnected(0));
  EXPECT_EQ(optimizer->numConnectedComponents(0), 2);

  EXPECT_FALSE(optimizer->isConnected(1));
  EXPECT_EQ(optimizer->numConnectedComponents(1), 2);

  EXPECT_FALSE(optimizer->isConnected(2));
  EXPECT_EQ(optimizer->numConnectedComponents(2), 3);
}

TEST(General, GraphIndexMapping) {
  auto optimizer = g2o::internal::createOptimizerForTests();

  int id = 0;
  auto p1 = std::make_shared<g2o::VertexPointXY>();
  p1->setId(id++);
  p1->setMarginalized(true);

  auto v0 = std::make_shared<g2o::VertexSE2>();
  v0->setId(id++);
  v0->setFixed(true);
  auto v1 = std::make_shared<g2o::VertexSE2>();
  v1->setId(id++);
  auto v2 = std::make_shared<g2o::VertexSE2>();
  v2->setId(id++);

  ASSERT_TRUE(optimizer->addVertex(p1));
  ASSERT_TRUE(optimizer->addVertex(v1));
  ASSERT_TRUE(optimizer->addVertex(v2));

  auto e0 = std::make_shared<g2o::EdgeSE2>();
  e0->setVertex(0, v0);
  e0->setVertex(1, v1);
  ASSERT_TRUE(optimizer->addEdge(e0));

  auto e1 = std::make_shared<g2o::EdgeSE2>();
  e1->setVertex(0, v1);
  e1->setVertex(1, v2);
  ASSERT_TRUE(optimizer->addEdge(e1));

  auto e2 = std::make_shared<g2o::EdgeSE2PointXY>();
  e2->setVertex(0, v1);
  e2->setVertex(1, p1);
  ASSERT_TRUE(optimizer->addEdge(e2));

  optimizer->initializeOptimization();

  // Check Hessian index
  EXPECT_NE(p1->hessianIndex(), -1);
  EXPECT_EQ(v0->hessianIndex(), -1);
  EXPECT_NE(v1->hessianIndex(), -1);
  EXPECT_NE(v2->hessianIndex(), -1);
  EXPECT_LE(v1->hessianIndex(), p1->hessianIndex());
  EXPECT_LE(v2->hessianIndex(), p1->hessianIndex());

  // Check order in index mapping
  ASSERT_THAT(optimizer->indexMapping(),
              UnorderedElementsAre(p1.get(), v1.get(), v2.get()));
  auto findVertex = [&optimizer](g2o::OptimizableGraph::Vertex* vertex) {
    return std::find(optimizer->indexMapping().begin(),
                     optimizer->indexMapping().end(), vertex);
  };
  auto p1_it = findVertex(p1.get());
  auto v1_it = findVertex(v1.get());
  auto v2_it = findVertex(v2.get());
  EXPECT_LE(v1_it, p1_it);
  EXPECT_LE(v2_it, p1_it);
}

namespace {
/**
 * Unary, binary and multi edges on two levels with all, some, and none of the
 * vertices being fixed. The vertices 0, 1, 4, 6, and 7 are fixed. The edges of
 * the vertices 6 and 7 only have fixed vertices.
 */
struct FixedAndFreeVertices {
  FixedAndFreeVertices() {
    for (const int id : {0, 1, 2, 3, 7}) {
      auto v = std::make_shared<g2o::VertexSE2>();
      v->setId(id);
      v->setEstimate(g2o::SE2(id, 0.1, 0.));
      optimizer.addVertex(v);
    }
    for (const int id : {4, 5, 6}) {
      auto v = std::make_shared<g2o::VertexPointXY>();
      v->setId(id);
      v->setEstimate(g2o::Vector2(id, 1.));
      optimizer.addVertex(v);
    }
    for (const int id : {0, 1, 4, 6, 7}) optimizer.vertex(id)->setFixed(true);
    for (const int level : {0, 1}) {
      odometry(0, 1, level);
      odometry(1, 2, level);
      odometry(2, 3, level);
      prior(0, level);
      prior(2, level);
      observations(0, {4}, level);
      observations(0, {5}, level);
      observations(1, {4, 6}, level);
      observations(1, {4, 5}, level);
    }
    prior(7, 0);
  }

  void add(const std::shared_ptr<g2o::OptimizableGraph::Edge>& e, int level) {
    e->setLevel(level);
    EXPECT_TRUE(optimizer.addEdge(e));
  }

  void odometry(int from, int to, int level) {
    auto e = std::make_shared<g2o::EdgeSE2>();
    e->setVertex(0, optimizer.vertex(from));
    e->setVertex(1, optimizer.vertex(to));
    e->setMeasurement(g2o::SE2(1.5, 0., 0.));
    add(e, level);
  }

  void prior(int id, int level) {
    auto e = std::make_shared<g2o::EdgeSE2Prior>();
    e->setVertex(0, optimizer.vertex(id));
    e->setMeasurement(g2o::SE2(0.5, 0.5, 0.));
    e->setInformation(g2o::Matrix3::Identity());
    add(e, level);
  }

  void observations(int pose, const std::vector<int>& points, int level) {
    auto e = std::make_shared<g2o::EdgeSE2LotsOfXY>();
    e->resize(points.size() + 1);
    e->setVertex(0, optimizer.vertex(pose));
    for (std::size_t i = 0; i < points.size(); ++i)
      e->setVertex(i + 1, optimizer.vertex(points[i]));
    e->setMeasurement(g2o::VectorX::Ones(e->dimension()));
    e->setInformation(g2o::MatrixX::Identity(e->dimension(), e->dimension()));
    add(e, level);
  }

  [[nodiscard]] std::vector<g2o::HyperGraph::IdType> activeVertexIds() const {
    std::vector<g2o::HyperGraph::IdType> ids;
    for (const auto& v : optimizer.activeVertices()) ids.push_back(v->id());
    return ids;
  }

  g2o::SparseOptimizer optimizer;
};
}  // namespace

TEST(General, InitializeOptimizationVariantsAgree) {
  for (const int level : {0, 1, -1}) {
    FixedAndFreeVertices data;
    g2o::HyperGraph::VertexSet vset;
    for (const auto& id_v : data.optimizer.vertices()) vset.insert(id_v.second);
    ASSERT_TRUE(data.optimizer.initializeOptimization(vset, level));
    const auto vertices = data.activeVertexIds();
    const auto edges = data.optimizer.activeEdges();
    data.optimizer.computeActiveErrors();
    const double chi2 = data.optimizer.activeChi2();

    // vertex 4 only has an edge which also has the free vertex 5
    EXPECT_THAT(vertices, ::testing::ElementsAre(0, 1, 2, 3, 4, 5));
    EXPECT_EQ(edges.size(), level < 0 ? 10U : 5U);
    for (const auto& e : edges) EXPECT_FALSE(e->allVerticesFixed());

    ASSERT_TRUE(data.optimizer.initializeOptimization(level));
    EXPECT_EQ(data.activeVertexIds(), vertices);
    EXPECT_EQ(data.optimizer.activeEdges(), edges);
    data.optimizer.computeActiveErrors();
    EXPECT_DOUBLE_EQ(data.optimizer.activeChi2(), chi2);
    EXPECT_DOUBLE_EQ(data.optimizer.activeRobustChi2(), chi2);

    // the initial guess is propagated without moving the fixed vertices
    const auto fixedPose =
        std::static_pointer_cast<g2o::VertexSE2>(data.optimizer.vertex(1));
    const g2o::Vector3 estimate = fixedPose->estimate().toVector();
    data.optimizer.computeInitialGuess();
    EXPECT_EQ(fixedPose->estimate().toVector(), estimate);

    g2o::HyperGraph::EdgeSet eset;
    for (const auto& e : data.optimizer.edges()) {
      auto* edge = static_cast<g2o::OptimizableGraph::Edge*>(e.get());
      if (level < 0 || edge->level() == level) eset.insert(e);
    }
    ASSERT_TRUE(data.optimizer.initializeOptimization(eset));
    EXPECT_EQ(data.activeVertexIds(), vertices);
    EXPECT_EQ(data.optimizer.activeEdges(), edges);
  }
}

TEST(General, InitializeOptimizationAllFixed) {
  FixedAndFreeVertices data;
  data.optimizer.setAlgorithm(
      g2o::internal::createOptimizerForTests()->solver());
  for (const auto& id_v : data.optimizer.vertices())
    static_cast<g2o::OptimizableGraph::Vertex*>(id_v.second.get())
        ->setFixed(true);

  g2o::HyperGraph::VertexSet vset;
  for (const auto& id_v : data.optimizer.vertices()) vset.insert(id_v.second);
  EXPECT_FALSE(data.optimizer.initializeOptimization(vset));
  EXPECT_FALSE(data.optimizer.initializeOptimization(-1));
  // the errors are constant and computed once for chi2() of the graph
  const double chi2 = data.optimizer.chi2();
  for (const auto& e : data.optimizer.edges())
    static_cast<g2o::OptimizableGraph::Edge*>(e.get())->computeError();
  EXPECT_DOUBLE_EQ(data.optimizer.chi2(), chi2);

  EXPECT_TRUE(data.optimizer.activeVertices().empty());
  EXPECT_TRUE(data.optimizer.activeEdges().empty());
  data.optimizer.computeInitialGuess();
  data.optimizer.computeActiveErrors();
  EXPECT_EQ(data.optimizer.activeChi2(), 0.);
  EXPECT_EQ(data.optimizer.optimize(1), -1);
}

TEST(General, GraphAddVertexAndClear) {
  auto optimizer = g2o::internal::createOptimizerForTests();

  auto v1 = std::make_shared<g2o::VertexSE2>();
  v1->setId(0);
  ASSERT_TRUE(optimizer->addVertex(v1));
  ASSERT_THAT(optimizer->vertices(), testing::SizeIs(1));

  // clearing
  optimizer->clear();
  ASSERT_THAT(optimizer->vertices(), testing::SizeIs(0));

  // re-add the same other optimizer again
  auto otherOptimizer = g2o::internal::createOptimizerForTests();
  ASSERT_TRUE(otherOptimizer->addVertex(v1));
  ASSERT_THAT(otherOptimizer->vertices(), testing::SizeIs(1));
}

TEST(General, GraphAddGraph) {
  auto optimizer = g2o::internal::createOptimizerForTests();

  auto v1 = std::make_shared<g2o::VertexSE2>();
  v1->setId(0);
  auto v2 = std::make_shared<g2o::VertexSE2>();
  v2->setId(1);

  optimizer->addVertex(v1);
  optimizer->addVertex(v2);

  auto e1 = std::make_shared<g2o::EdgeSE2>();
  e1->setVertex(0, v1);
  e1->setVertex(1, v2);
  optimizer->addEdge(e1);

  auto extractVertexIds = [](const g2o::SparseOptimizer& graph) {
    std::vector<g2o::HyperGraph::IdType> vertex_ids;
    for (const auto& id_v : graph.vertices()) vertex_ids.push_back(id_v.first);
    return vertex_ids;
  };

  auto extractEdgeIds = [](const g2o::SparseOptimizer& graph) {
    std::vector<std::pair<int, int>> edge_ids;
    for (const auto& e : graph.edges()) {
      const auto* edge = dynamic_cast<g2o::SparseOptimizer::Edge*>(e.get());
      edge_ids.emplace_back(edge->vertices()[0]->id(),
                            edge->vertices()[1]->id());
    }
    return edge_ids;
  };

  auto extractParamIds = [](const g2o::SparseOptimizer& graph) {
    std::vector<g2o::HyperGraph::IdType> param_ids;
    for (const auto& p : graph.parameters()) param_ids.push_back(p.first);
    return param_ids;
  };

  const std::vector<g2o::HyperGraph::IdType> param_ids =
      extractParamIds(*optimizer);
  const std::vector<g2o::HyperGraph::IdType> vertex_ids =
      extractVertexIds(*optimizer);
  const std::vector<std::pair<int, int>> edge_ids = extractEdgeIds(*optimizer);

  g2o::SparseOptimizer fresh_graph;
  fresh_graph.addGraph(*optimizer);

  EXPECT_THAT(optimizer->vertices(), IsEmpty());
  EXPECT_THAT(optimizer->edges(), IsEmpty());
  EXPECT_THAT(extractParamIds(*optimizer), IsEmpty());

  EXPECT_THAT(extractParamIds(fresh_graph),
              UnorderedElementsAreArray(param_ids));
  EXPECT_THAT(extractVertexIds(fresh_graph),
              UnorderedElementsAreArray(vertex_ids));
  EXPECT_THAT(extractEdgeIds(fresh_graph), UnorderedElementsAreArray(edge_ids));
}

TEST(General, GraphAddEdgeNoRequiredParam) {
  auto optimizer = g2o::internal::createOptimizerForTests();

  auto poseVertex = std::make_shared<g2o::VertexSE3>();
  poseVertex->setId(0);
  optimizer->addVertex(poseVertex);

  auto pointVertex = std::make_shared<g2o::VertexPointXYZ>();
  pointVertex->setId(1);
  optimizer->addVertex(pointVertex);

  auto edge = std::make_shared<g2o::EdgeSE3PointXYZ>();
  edge->setVertex(0, poseVertex);
  edge->setVertex(1, pointVertex);

  EXPECT_FALSE(optimizer->addEdge(edge));

  optimizer->clear();
}

TEST(General, GraphChangeId) {
  std::unique_ptr<g2o::SparseOptimizer> optimizer(
      g2o::internal::createOptimizerForTests());

  auto v1 = std::make_shared<g2o::VertexSE2>();
  v1->setId(0);
  auto v2 = std::make_shared<g2o::VertexSE2>();
  v2->setId(1);
  optimizer->addVertex(v1);

  EXPECT_EQ(v1->id(), 0);
  auto aux = std::static_pointer_cast<g2o::HyperGraph::Vertex>(v1);
  const bool changed_id = optimizer->changeId(aux, 42);
  EXPECT_TRUE(changed_id);
  EXPECT_EQ(v1->id(), 42);

  EXPECT_EQ(v2->id(), 1);
  aux = std::static_pointer_cast<g2o::HyperGraph::Vertex>(v2);

  const bool not_changed = optimizer->changeId(aux, 17);
  EXPECT_FALSE(not_changed);
  EXPECT_EQ(v2->id(), 1);
}

class PublicRenamedTypesGraph : public g2o::OptimizableGraph {
 public:
  const std::unordered_map<std::string, std::string>& renamedTypesLookup()
      const {
    return renamedTypesLookup_;
  }
};

TEST(General, RenamedTypesFromString) {
  using namespace testing;  // NOLINT
  PublicRenamedTypesGraph optimizer;

  EXPECT_THAT(optimizer.renamedTypesLookup(), IsEmpty());

  optimizer.setRenamedTypesFromString("VERTEX_SE2:foobar");
  ASSERT_THAT(optimizer.renamedTypesLookup(), IsEmpty());

  optimizer.setRenamedTypesFromString("VERTEX_SE2:foobar=DoesNotExist");
  ASSERT_THAT(optimizer.renamedTypesLookup(), IsEmpty());

  optimizer.setRenamedTypesFromString("VERTEX_SE2:foobar=VERTEX_SE2");
  EXPECT_THAT(optimizer.renamedTypesLookup(), SizeIs(1));
  EXPECT_THAT(optimizer.renamedTypesLookup(),
              Contains(Key("VERTEX_SE2:foobar")));
  EXPECT_THAT(optimizer.renamedTypesLookup(),
              Contains(Pair("VERTEX_SE2:foobar", "VERTEX_SE2")));
}

TEST(General, SetEstimateData) {
  g2o::VertexSE2 vertex;

  std::vector<double> data_vector = {1., 2., 3.};
  vertex.setEstimateData(data_vector.data());
  EXPECT_THAT(
      print_wrap(vertex.estimate().toVector()),
      g2o::internal::EigenApproxEqual(print_wrap(g2o::Vector3(1, 2, 3)), 1e-3));

  vertex.setEstimateData(g2o::Vector3(3, 2, 1));
  EXPECT_THAT(
      print_wrap(vertex.estimate().toVector()),
      g2o::internal::EigenApproxEqual(print_wrap(g2o::Vector3(3, 2, 1)), 1e-3));

  vertex.setEstimateData(std::vector<double>({0.1, 0.2, 0.3}));
  EXPECT_THAT(print_wrap(vertex.estimate().toVector()),
              g2o::internal::EigenApproxEqual(
                  print_wrap(g2o::Vector3(0.1, 0.2, 0.3)), 1e-3));

  g2o::VectorX estimate_data;
  ASSERT_THAT(vertex.getEstimateData(estimate_data), IsTrue());
  EXPECT_THAT(print_wrap(estimate_data),
              g2o::internal::EigenApproxEqual(
                  print_wrap(g2o::Vector3(0.1, 0.2, 0.3)), 1e-3));

  vertex.setMinimalEstimateData(data_vector.data());
  EXPECT_THAT(
      print_wrap(vertex.estimate().toVector()),
      g2o::internal::EigenApproxEqual(print_wrap(g2o::Vector3(1, 2, 3)), 1e-3));

  vertex.setMinimalEstimateData(g2o::Vector3(3, 2, 1));
  EXPECT_THAT(
      print_wrap(vertex.estimate().toVector()),
      g2o::internal::EigenApproxEqual(print_wrap(g2o::Vector3(3, 2, 1)), 1e-3));

  vertex.setMinimalEstimateData(std::vector<double>({0.1, 0.2, 0.3}));
  EXPECT_THAT(print_wrap(vertex.estimate().toVector()),
              g2o::internal::EigenApproxEqual(
                  print_wrap(g2o::Vector3(0.1, 0.2, 0.3)), 1e-3));

  estimate_data.setZero();
  ASSERT_THAT(vertex.getMinimalEstimateData(estimate_data), IsTrue());
  EXPECT_THAT(print_wrap(estimate_data),
              g2o::internal::EigenApproxEqual(
                  print_wrap(g2o::Vector3(0.1, 0.2, 0.3)), 1e-3));
}

/**
 * Fixture to test saving and loading of a graph.
 * Here, we will have a simple graph with N nodes and N edges.
 * We use for saving and loading.
 */
class GeneralGraphOperations : public ::testing::Test {
 protected:
  void SetUp() override {
    optimizer_ = g2o::internal::createOptimizerForTests();

    // Add vertices
    for (size_t i = 0; i < kNumVertices; ++i) {
      auto v = std::make_shared<g2o::VertexSE2>();
      v->setEstimate(g2o::SE2());
      v->setId(i);
      v->setFixed(i == 0);  // fix the first vertex
      optimizer_->addVertex(v);
    }

    // Add edges
    for (size_t i = 0; i < kNumVertices; ++i) {
      auto e1 = std::make_shared<g2o::EdgeSE2>();
      e1->vertices()[0] = optimizer_->vertex((i + 0) % kNumVertices);
      e1->vertices()[1] = optimizer_->vertex((i + 1) % kNumVertices);
      e1->setMeasurement(g2o::SE2(1., 0., 0.));
      e1->setInformation(g2o::EdgeSE2::InformationType::Identity());
      optimizer_->addEdge(e1);
    }
  }

  // void TearDown() override {}

  //! recover the vertex IDs from a output generated by OptimizableGraph::save()
  static std::vector<int> parseVertexIds(std::istream& is) {
    std::vector<int> result;
    std::stringstream currentLine;
    while (g2o::readLine(is, currentLine) >= 0) {
      std::string token;
      currentLine >> token;
      if (g2o::strStartsWith(token, "VERTEX_")) {
        int id;
        currentLine >> id;
        result.push_back(id);
      }
    }
    return result;
  }

  //! recover the fixed IDs from a output generated by OptimizableGraph::save()
  static std::vector<int> parseFixedIds(std::istream& is) {
    std::vector<int> result;
    std::stringstream currentLine;
    while (g2o::readLine(is, currentLine) >= 0) {
      std::string token;
      currentLine >> token;
      if (token == "FIX") {
        int id;
        while (currentLine >> id) result.push_back(id);
      }
    }
    return result;
  }

  //! recover the vertex IDs of the edges from a output generated by
  //! OptimizableGraph::save()
  static std::vector<std::pair<int, int>> parseEdgeIds(std::istream& is) {
    std::vector<std::pair<int, int>> result;
    std::stringstream currentLine;
    while (g2o::readLine(is, currentLine) >= 0) {
      std::string token;
      currentLine >> token;
      if (g2o::strStartsWith(token, "EDGE_")) {
        int id1;
        int id2;
        currentLine >> id1 >> id2;
        result.emplace_back(id1, id2);
      }
    }
    return result;
  }

  //! helper method to restart reading at the start of a stream
  static void resetStream(std::istream& is) {
    is.clear();
    is.seekg(0, std::ios::beg);
  }

  //! returns the expected Vertex IDs of the fixture
  static std::vector<int> expectedIds() {
    std::vector<int> result(kNumVertices);
    std::iota(result.begin(), result.end(), 0);
    return result;
  }

  //! returns the expected Vertex IDs of the edges of the fixture
  static std::vector<std::pair<int, int>> expectedEdgeIds() {
    std::vector<std::pair<int, int>> result;
    result.reserve(kNumVertices);
    for (size_t i = 0; i < kNumVertices; ++i)
      result.emplace_back((i + 0) % kNumVertices, (i + 1) % kNumVertices);
    return result;
  }

  [[nodiscard]] std::map<int, g2o::Vector3> vertexEstimates() const {
    std::map<int, g2o::Vector3> result;
    for (const auto& idV : optimizer_->vertices()) {
      auto* v = dynamic_cast<g2o::VertexSE2*>(idV.second.get());
      result[idV.first] = v->estimate().toVector();
    }
    return result;
  }

  //! returns the expected Vertex IDs of the fixture
  [[nodiscard]] std::vector<g2o::HyperGraph::IdType> fixedIds() const {
    std::vector<g2o::HyperGraph::IdType> result;
    for (const auto& idV : optimizer_->vertices()) {
      auto* v = dynamic_cast<g2o::OptimizableGraph::Vertex*>(idV.second.get());
      if (v->fixed()) result.push_back(v->id());
    }
    return result;
  }

  std::shared_ptr<g2o::SparseOptimizer> optimizer_;
  static constexpr size_t kNumVertices = 5;
};

constexpr size_t GeneralGraphOperations::kNumVertices;

TEST_F(GeneralGraphOperations, SavingGraph) {
  std::stringstream graphData;
  optimizer_->save(graphData);

  // Analyze the written graph data
  resetStream(graphData);
  auto vertexIds = parseVertexIds(graphData);
  resetStream(graphData);
  auto fixedIds = parseFixedIds(graphData);
  resetStream(graphData);
  auto edgeIds = parseEdgeIds(graphData);

  EXPECT_THAT(vertexIds, testing::ElementsAreArray(expectedIds()));
  EXPECT_THAT(fixedIds, testing::ElementsAre(0));
  EXPECT_THAT(edgeIds, testing::ElementsAreArray(expectedEdgeIds()));
}

namespace {
using KeyIntVector = std::vector<decltype(testing::Key(42))>;
static KeyIntVector VectorIntToKeys(const std::vector<int>& keys) {  // NOLINT
  KeyIntVector matchers;
  for (const auto& val : keys) matchers.push_back(testing::Key(val));
  return matchers;
}
}  // namespace

TEST_F(GeneralGraphOperations, LoadingGraph) {
  std::stringstream graphData;
  optimizer_->save(graphData);

  // clear the graph and make sure it is actually empty
  optimizer_->clear();
  ASSERT_THAT(optimizer_->vertices(), testing::SizeIs(0));
  ASSERT_THAT(optimizer_->edges(), testing::SizeIs(0));

  // load the graph and test the loaded vertices and edges
  optimizer_->load(graphData);
  ASSERT_THAT(optimizer_->vertices(), testing::SizeIs(kNumVertices));
  ASSERT_THAT(optimizer_->edges(), testing::SizeIs(kNumVertices));
  ASSERT_THAT(optimizer_->dimensions(), testing::UnorderedElementsAre(3));

  ASSERT_THAT(optimizer_->vertices(), testing::UnorderedElementsAreArray(
                                          VectorIntToKeys(expectedIds())));
  ASSERT_THAT(
      optimizer_->edges(),
      testing::Each(testing::Pointee(testing::Property(
          &g2o::OptimizableGraph::Edge::vertices, testing::SizeIs(2)))));
  ASSERT_THAT(optimizer_->edges(),
              testing::Each(testing::ResultOf(
                  [](const std::shared_ptr<g2o::HyperGraph::Edge>& e) {
                    return std::make_pair(e->vertex(0)->id(),
                                          e->vertex(1)->id());
                  },
                  testing::AnyOfArray(expectedEdgeIds()))));
}

TEST_F(GeneralGraphOperations, SaveSubsetVertices) {
  g2o::OptimizableGraph::VertexSet verticesToSave{optimizer_->vertex(0),
                                                  optimizer_->vertex(1)};

  std::stringstream graphData;
  optimizer_->saveSubset(graphData, verticesToSave);
  optimizer_->clear();

  optimizer_->load(graphData);
  EXPECT_THAT(optimizer_->vertices(), testing::SizeIs(2));
  EXPECT_THAT(optimizer_->edges(), testing::SizeIs(1));
  EXPECT_THAT(optimizer_->vertices(),
              testing::UnorderedElementsAreArray(VectorIntToKeys({0, 1})));
}

TEST_F(GeneralGraphOperations, SaveSubsetEdges) {
  g2o::OptimizableGraph::EdgeSet edgesToSave;
  std::copy_if(optimizer_->edges().begin(), optimizer_->edges().end(),
               std::inserter(edgesToSave, edgesToSave.end()),
               [](const g2o::HyperGraph::EdgeSet::value_type& e) {
                 return e->vertices().size() == 2 && e->vertex(0)->id() == 1 &&
                        e->vertex(1)->id() == 2;
               });

  ASSERT_THAT(edgesToSave, testing::SizeIs(1));

  std::stringstream graphData;
  optimizer_->saveSubset(graphData, edgesToSave);
  optimizer_->clear();

  optimizer_->load(graphData);
  EXPECT_THAT(optimizer_->vertices(), testing::SizeIs(2));
  EXPECT_THAT(optimizer_->edges(), testing::SizeIs(1));
  EXPECT_THAT(optimizer_->vertices(),
              testing::UnorderedElementsAreArray(VectorIntToKeys({1, 2})));
}

TEST_F(GeneralGraphOperations, PushPopActiveVertices) {
  optimizer_->initializeOptimization();
  const std::map<int, g2o::Vector3> originalEstimates = vertexEstimates();

  // push and apply some transformation
  optimizer_->push();
  for (const auto& idV : optimizer_->vertices()) {
    auto* v = dynamic_cast<g2o::VertexSE2*>(idV.second.get());
    v->setEstimate(v->estimate() * g2o::SE2(idV.first, 0, 0));
    ASSERT_THAT(v->stackSize(), testing::Eq(1));
  }
  // the estimates should differ now
  const std::map<int, g2o::Vector3> changedEstimates = vertexEstimates();
  ASSERT_THAT(originalEstimates, testing::Ne(changedEstimates));
  // recover
  optimizer_->pop();
  const std::map<int, g2o::Vector3> recoveredEstimates = vertexEstimates();
  ASSERT_THAT(originalEstimates, testing::Eq(recoveredEstimates));
  for (const auto& idV : optimizer_->vertices()) {
    auto* v = dynamic_cast<g2o::VertexSE2*>(idV.second.get());
    ASSERT_THAT(v->stackSize(), testing::Eq(0));
  }
}

TEST_F(GeneralGraphOperations, PushDiscardActiveVertices) {
  optimizer_->initializeOptimization();
  const std::map<int, g2o::Vector3> originalEstimates = vertexEstimates();

  // push and apply some transformation
  optimizer_->push();
  for (const auto& idV : optimizer_->vertices()) {
    auto* v = dynamic_cast<g2o::VertexSE2*>(idV.second.get());
    v->setEstimate(v->estimate() * g2o::SE2(idV.first, 0, 0));
    ASSERT_THAT(v->stackSize(), testing::Eq(1));
  }
  // the estimates should differ now
  const std::map<int, g2o::Vector3> changedEstimates = vertexEstimates();
  ASSERT_THAT(originalEstimates, testing::Ne(changedEstimates));
  // recover
  optimizer_->discardTop();
  const std::map<int, g2o::Vector3> recoveredEstimates = vertexEstimates();
  ASSERT_THAT(originalEstimates, testing::Ne(recoveredEstimates));
  ASSERT_THAT(changedEstimates, testing::Eq(recoveredEstimates));
  for (const auto& idV : optimizer_->vertices()) {
    auto* v = dynamic_cast<g2o::VertexSE2*>(idV.second.get());
    ASSERT_THAT(v->stackSize(), testing::Eq(0));
  }
}

TEST_F(GeneralGraphOperations, PushPopOptimizableGraph) {
  const std::map<int, g2o::Vector3> originalEstimates = vertexEstimates();

  // push and apply some transformation
  optimizer_->OptimizableGraph::push();
  for (const auto& idV : optimizer_->vertices()) {
    auto* v = dynamic_cast<g2o::VertexSE2*>(idV.second.get());
    v->setEstimate(v->estimate() * g2o::SE2(idV.first * 2, 0, 0));
    ASSERT_THAT(v->stackSize(), testing::Eq(1));
  }
  // the estimates should differ now
  const std::map<int, g2o::Vector3> changedEstimates = vertexEstimates();
  ASSERT_THAT(originalEstimates, testing::Ne(changedEstimates));
  // recover
  optimizer_->OptimizableGraph::pop();
  const std::map<int, g2o::Vector3> recoveredEstimates = vertexEstimates();
  ASSERT_THAT(originalEstimates, testing::Eq(recoveredEstimates));
  for (const auto& idV : optimizer_->vertices()) {
    auto* v = dynamic_cast<g2o::VertexSE2*>(idV.second.get());
    ASSERT_THAT(v->stackSize(), testing::Eq(0));
  }
}

TEST_F(GeneralGraphOperations, PushDiscardOptimizableGraph) {
  optimizer_->initializeOptimization();
  const std::map<int, g2o::Vector3> originalEstimates = vertexEstimates();

  // push and apply some transformation
  optimizer_->OptimizableGraph::push();
  for (const auto& idV : optimizer_->vertices()) {
    auto* v = dynamic_cast<g2o::VertexSE2*>(idV.second.get());
    v->setEstimate(v->estimate() * g2o::SE2(idV.first * 3, 0, 0));
    ASSERT_THAT(v->stackSize(), testing::Eq(1));
  }
  // the estimates should differ now
  const std::map<int, g2o::Vector3> changedEstimates = vertexEstimates();
  ASSERT_THAT(originalEstimates, testing::Ne(changedEstimates));
  // recover
  optimizer_->OptimizableGraph::discardTop();
  const std::map<int, g2o::Vector3> recoveredEstimates = vertexEstimates();
  ASSERT_THAT(originalEstimates, testing::Ne(recoveredEstimates));
  ASSERT_THAT(changedEstimates, testing::Eq(recoveredEstimates));
  for (const auto& idV : optimizer_->vertices()) {
    auto* v = dynamic_cast<g2o::VertexSE2*>(idV.second.get());
    ASSERT_THAT(v->stackSize(), testing::Eq(0));
  }
}

TEST_F(GeneralGraphOperations, PushPopDiscardSubset) {
  g2o::HyperGraph::VertexSet pushingSet = {optimizer_->vertex(0),
                                           optimizer_->vertex(2)};
  g2o::HyperGraph::VertexSet notPushedSet;
  for (const auto& idV : optimizer_->vertices()) {
    if (pushingSet.count(idV.second) == 0) notPushedSet.insert(idV.second);
  }

  for (int operation = 0; operation < 2; ++operation) {
    // push
    optimizer_->push(pushingSet);
    for (const auto& elem : pushingSet) {
      auto* v = dynamic_cast<g2o::OptimizableGraph::Vertex*>(elem.get());
      ASSERT_THAT(v->stackSize(), testing::Eq(1));
    }
    for (const auto& elem : notPushedSet) {
      auto* v = dynamic_cast<g2o::OptimizableGraph::Vertex*>(elem.get());
      ASSERT_THAT(v->stackSize(), testing::Eq(0));
    }
    // pop or discard
    if (operation == 0)
      optimizer_->pop(pushingSet);
    else
      optimizer_->discardTop(pushingSet);
    for (const auto& idV : optimizer_->vertices()) {
      auto* v = dynamic_cast<g2o::VertexSE2*>(idV.second.get());
      ASSERT_THAT(v->stackSize(), testing::Eq(0));
    }
  }
}

TEST_F(GeneralGraphOperations, FixSubset) {
  EXPECT_THAT(fixedIds(),
              testing::ElementsAre(0));  // just vertex with ID zero is fixed

  g2o::HyperGraph::VertexSet fixingSet;
  fixingSet.insert(optimizer_->vertex(1));

  optimizer_->setFixed(fixingSet, true);
  EXPECT_THAT(fixedIds(), testing::WhenSorted(testing::ElementsAre(0, 1)));

  optimizer_->setFixed(fixingSet, false);
  EXPECT_THAT(fixedIds(), testing::ElementsAre(0));
}

TEST_F(GeneralGraphOperations, TrivialInit) {
  optimizer_->initializeOptimization();

  optimizer_->computeActiveErrors();
  ASSERT_THAT(optimizer_->activeVertices(), testing::SizeIs(kNumVertices));
  ASSERT_THAT(optimizer_->activeChi2(), testing::Gt(0.));
  ASSERT_TRUE(optimizer_->verifyInformationMatrices());

  ASSERT_THAT(
      optimizer_->activeVertices(),
      testing::Each(testing::ResultOf(
          [this](const std::shared_ptr<g2o::OptimizableGraph::Vertex>& v) {
            return optimizer_->findActiveVertex(v.get());
          },
          testing::Not(testing::Eq(optimizer_->activeVertices().end())))));

  std::map<int, g2o::Vector3> estimates = vertexEstimates();
  for (size_t i = 1; i < kNumVertices; ++i)
    ASSERT_DOUBLE_EQ(0, estimates[i].norm());
  optimizer_->computeInitialGuess();
  estimates = vertexEstimates();
  for (size_t i = 1; i < kNumVertices; ++i) ASSERT_LT(0, estimates[i].norm());
}

TEST_F(GeneralGraphOperations, EdgeInit) {
  auto e = std::dynamic_pointer_cast<g2o::OptimizableGraph::Edge>(
      *optimizer_->edges().begin());
  auto e2 = std::dynamic_pointer_cast<g2o::OptimizableGraph::Edge>(
      *std::next(optimizer_->edges().begin()));
  g2o::HyperGraph::EdgeSet eset = {e};

  optimizer_->initializeOptimization(eset);

  EXPECT_THAT(optimizer_->activeVertices(), testing::SizeIs(2));
  EXPECT_THAT(optimizer_->activeEdges(), testing::SizeIs(1));
  EXPECT_THAT(optimizer_->findActiveEdge(e.get()),
              testing::Not(testing::Eq(optimizer_->activeEdges().end())));
  EXPECT_THAT(optimizer_->findActiveEdge(e2.get()),
              testing::Eq(optimizer_->activeEdges().end()));
}

TEST_F(GeneralGraphOperations, Gauge) {
  optimizer_->initializeOptimization();

  EXPECT_THAT(optimizer_->gaugeFreedom(), testing::IsFalse());
  EXPECT_THAT(optimizer_->findGauge(), testing::NotNull());

  optimizer_->vertex(0)->setFixed(false);
  EXPECT_THAT(optimizer_->gaugeFreedom(), testing::IsTrue());
  EXPECT_THAT(optimizer_->findGauge(), testing::NotNull());
}

TEST_F(GeneralGraphOperations, Dimensions) {
  optimizer_->initializeOptimization();

  EXPECT_EQ(optimizer_->maxDimension(), 3);
  EXPECT_THAT(optimizer_->dimensions(), testing::UnorderedElementsAre(3));

  auto point = std::make_shared<g2o::VertexPointXY>();
  point->setId(kNumVertices + 1);
  optimizer_->addVertex(point);

  EXPECT_EQ(optimizer_->maxDimension(), 3);
  EXPECT_THAT(optimizer_->dimensions(), testing::UnorderedElementsAre(2, 3));
}

TEST_F(GeneralGraphOperations, VerifyInformationMatrices) {
  optimizer_->initializeOptimization();

  ASSERT_TRUE(optimizer_->verifyInformationMatrices());

  auto e1 = std::make_shared<g2o::EdgeSE2>();
  e1->vertices()[0] = optimizer_->vertex(0);
  e1->vertices()[1] = optimizer_->vertex(1);
  e1->setMeasurement(g2o::SE2(2., 0., 0.));
  e1->setInformation(-1 * g2o::EdgeSE2::InformationType::Identity());
  optimizer_->addEdge(e1);

  auto e2 = std::make_shared<g2o::EdgeSE2>();
  e2->vertices()[0] = optimizer_->vertex(1);
  e2->vertices()[1] = optimizer_->vertex(2);
  e2->setMeasurement(g2o::SE2(1., 2., 0.));
  g2o::EdgeSE2::InformationType infoMat =
      g2o::EdgeSE2::InformationType::Identity();
  infoMat(1, 2) = 1;
  e2->setInformation(infoMat);
  optimizer_->addEdge(e2);

  ASSERT_FALSE(optimizer_->verifyInformationMatrices(true));
}

TEST_F(GeneralGraphOperations, SolverSuitable) {
  g2o::OptimizationAlgorithmProperty solverPropertyVar;
  solverPropertyVar.requiresMarginalize = false;
  solverPropertyVar.poseDim = -1;
  solverPropertyVar.landmarkDim = -1;

  g2o::OptimizationAlgorithmProperty solverPropertyFix32;
  solverPropertyFix32.requiresMarginalize = true;
  solverPropertyFix32.poseDim = 3;
  solverPropertyFix32.landmarkDim = 2;

  g2o::OptimizationAlgorithmProperty solverPropertyFix63;
  solverPropertyFix63.requiresMarginalize = true;
  solverPropertyFix63.poseDim = 6;
  solverPropertyFix63.landmarkDim = 3;

  const std::unordered_set<int> vertexDims = {2, 3};
  const std::unordered_set<int> vertexDimsNoMatch = {1, 5};

  EXPECT_TRUE(optimizer_->isSolverSuitable(solverPropertyVar));
  EXPECT_TRUE(optimizer_->isSolverSuitable(solverPropertyVar, vertexDims));
  EXPECT_TRUE(
      optimizer_->isSolverSuitable(solverPropertyVar, vertexDimsNoMatch));

  EXPECT_TRUE(optimizer_->isSolverSuitable(solverPropertyFix32));
  EXPECT_TRUE(optimizer_->isSolverSuitable(solverPropertyFix32, vertexDims));
  EXPECT_FALSE(
      optimizer_->isSolverSuitable(solverPropertyFix32, vertexDimsNoMatch));

  EXPECT_FALSE(optimizer_->isSolverSuitable(solverPropertyFix63));
  EXPECT_FALSE(optimizer_->isSolverSuitable(solverPropertyFix63, vertexDims));
  EXPECT_FALSE(
      optimizer_->isSolverSuitable(solverPropertyFix63, vertexDimsNoMatch));
}

TEST_F(GeneralGraphOperations, SharedOwnerShip) {
  using Ptr = std::shared_ptr<g2o::HyperGraph::Vertex>;
  using IdVertexPair = std::pair<int, Ptr>;

  g2o::HyperGraph::VertexIDMap verticesMap = optimizer_->vertices();
  optimizer_->clear();

  // currently vertices are owned by our array and the edges
  ASSERT_THAT(
      verticesMap,
      testing::Each(Field(&IdVertexPair::second,
                          testing::Property(&Ptr::use_count, testing::Ge(1)))));

  const Ptr singleVertex = verticesMap.begin()->second;
  verticesMap.clear();
  ASSERT_THAT(singleVertex.use_count(), testing::Eq(1));
}

TEST_F(GeneralGraphOperations, JacWorkspace) {
  JacobianWorkspaceTestAdapter workspace;
  ASSERT_THAT(workspace.maxDimension(), testing::Le(0));
  ASSERT_THAT(workspace.maxNumVertices(), testing::Le(0));

  auto vertex_id_edge_lookup = optimizer_->createVertexEdgeLookup();

  auto root = optimizer_->vertex(0);
  std::shared_ptr<g2o::HyperGraph::Edge> first_edge =
      vertex_id_edge_lookup.lookup(root->id()).first->second.front();
  workspace.updateSize(*first_edge, true);
  EXPECT_THAT(workspace.maxDimension(), testing::Eq(9));
  EXPECT_THAT(workspace.maxNumVertices(), testing::Eq(2));
  EXPECT_THAT(workspace.workspace(), testing::IsEmpty());

  workspace.updateSize(5, 23, true);
  EXPECT_THAT(workspace.maxDimension(), testing::Eq(23));
  EXPECT_THAT(workspace.maxNumVertices(), testing::Eq(5));
  EXPECT_THAT(workspace.workspace(), testing::IsEmpty());

  workspace.updateSize(*optimizer_, true);
  EXPECT_THAT(workspace.maxDimension(), testing::Eq(9));
  EXPECT_THAT(workspace.maxNumVertices(), testing::Eq(2));
  EXPECT_THAT(workspace.workspace(), testing::IsEmpty());

  bool allocated = workspace.allocate();
  EXPECT_THAT(allocated, testing::IsTrue());
  ASSERT_THAT(workspace.workspace(), testing::SizeIs(2));
  EXPECT_THAT(workspace.workspace(),
              testing::Each(testing::SizeIs(workspace.maxDimension())));

  for (int i = 0; i < 2; ++i) {
    EXPECT_THAT(workspace.workspaceForVertex(i), testing::NotNull());
  }

  for (auto& wp : workspace.workspace()) wp.array() = 1;
  workspace.setZero();
  EXPECT_THAT(
      workspace.workspace(),
      testing::Each(testing::ResultOf(
          [](const g2o::VectorX& vec) { return vec.isApproxToConstant(0); },
          testing::IsTrue())));
}

TEST_F(GeneralGraphOperations, HyperGraphVertex) {
  const int target_id = kNumVertices / 2;

  std::shared_ptr<g2o::OptimizableGraph::Vertex> vertex =
      optimizer_->vertex(target_id);
  std::shared_ptr<g2o::HyperGraph::Vertex> hg_vertex =
      optimizer_->HyperGraph::vertex(target_id);

  EXPECT_THAT(vertex.get(), Eq(hg_vertex.get()));
}

TEST_F(GeneralGraphOperations, Hash) {
  size_t hash_initial = optimizer_->hash();

  auto v = std::make_shared<g2o::VertexSE2>();
  v->setEstimate(g2o::SE2(1, 2, 3));
  v->setId(100);
  optimizer_->addVertex(v);
  size_t hash_after_vertex = optimizer_->hash();
  EXPECT_THAT(hash_initial, Ne(hash_after_vertex));

  auto e1 = std::make_shared<g2o::EdgeSE2>();
  e1->vertices()[0] = optimizer_->vertex(1 % kNumVertices);
  e1->vertices()[1] = optimizer_->vertex(3 % kNumVertices);
  e1->setMeasurement(g2o::SE2(1., 0., 0.));
  e1->setInformation(g2o::EdgeSE2::InformationType::Identity());
  optimizer_->addEdge(e1);

  size_t hash_after_edge = optimizer_->hash();
  EXPECT_THAT(hash_after_vertex, Ne(hash_after_edge));
  EXPECT_THAT(hash_initial, Ne(hash_after_edge));
}

TEST_F(GeneralGraphOperations, HashWithEstimate) {
  size_t hash_initial_no_estimate = optimizer_->hash();
  size_t hash_initial = optimizer_->hash(true);
  EXPECT_THAT(hash_initial, Ne(hash_initial_no_estimate));

  auto v = std::static_pointer_cast<g2o::VertexSE2>(optimizer_->vertex(0));
  v->setEstimate(g2o::SE2(1, 2, 3));
  size_t hash_after_estimate_change = optimizer_->hash(true);
  EXPECT_THAT(hash_initial, Ne(hash_after_estimate_change));
}

namespace {

class TreeVisitor : public g2o::HyperDijkstra::TreeAction {
 public:
  double perform(
      const std::shared_ptr<g2o::HyperGraph::Vertex>& v,
      const std::shared_ptr<g2o::HyperGraph::Vertex>& /*parent*/,
      const std::shared_ptr<g2o::HyperGraph::Edge>& /*edge*/) override {
    visited_ids_.insert(v->id());
    return 1.;
  }

  const std::unordered_set<g2o::HyperGraph::IdType>& visitedIds() const {
    return visited_ids_;
  }

 protected:
  std::unordered_set<g2o::HyperGraph::IdType> visited_ids_;
};

std::vector<int> range_helper(int range) {
  std::vector<int> result(range);
  std::iota(result.begin(), result.end(), 0);
  return result;
}
}  // namespace

TEST_F(GeneralGraphOperations, HyperDijkstraVisitor) {
  g2o::UniformCostFunction uniformCost;
  g2o::HyperDijkstra hyperDijkstra(*optimizer_);
  hyperDijkstra.shortestPaths(optimizer_->vertex(0), uniformCost);

  g2o::HyperDijkstra::computeTree(hyperDijkstra.adjacencyMap());
  TreeVisitor treeVisitor;
  g2o::HyperDijkstra::visitAdjacencyMap(hyperDijkstra.adjacencyMap(),
                                        treeVisitor);
  EXPECT_THAT(treeVisitor.visitedIds(), testing::SizeIs(kNumVertices));
  EXPECT_THAT(treeVisitor.visitedIds(),
              testing::UnorderedElementsAreArray(range_helper(kNumVertices)));
}

TEST_F(GeneralGraphOperations, ChangeIdToExistingId) {
  std::shared_ptr<g2o::HyperGraph::Vertex> v = optimizer_->vertex(0);
  const size_t numVertices = optimizer_->vertices().size();

  EXPECT_FALSE(optimizer_->changeId(v, 1));
  EXPECT_EQ(0, v->id());
  EXPECT_THAT(optimizer_->vertices(), SizeIs(numVertices));
  EXPECT_EQ(v, optimizer_->vertex(0));

  const int unusedId = 12345;
  EXPECT_TRUE(optimizer_->changeId(v, unusedId));
  EXPECT_THAT(optimizer_->vertices(), SizeIs(numVertices));
  EXPECT_EQ(v, optimizer_->vertex(unusedId));
  EXPECT_EQ(nullptr, optimizer_->vertex(0));
}

TEST_F(GeneralGraphOperations, RemoveVertexRemovesEdges) {
  const std::shared_ptr<g2o::HyperGraph::Vertex> v = optimizer_->vertex(1);
  const size_t numEdges = optimizer_->edges().size();
  const auto connected = std::count_if(
      optimizer_->edges().begin(), optimizer_->edges().end(),
      [&v](const auto& e) {
        return std::count(e->vertices().begin(), e->vertices().end(), v) > 0;
      });
  ASSERT_GT(connected, 0);

  // a different vertex having the same ID
  auto other = std::make_shared<g2o::VertexSE2>();
  other->setId(v->id());
  EXPECT_FALSE(optimizer_->removeVertex(other));
  EXPECT_THAT(optimizer_->edges(), SizeIs(numEdges));

  EXPECT_TRUE(optimizer_->removeVertex(v));
  EXPECT_THAT(optimizer_->edges(), SizeIs(numEdges - connected));

  // the vertex must not be part of the optimization anymore
  optimizer_->initializeOptimization();
  EXPECT_THAT(optimizer_->activeVertices(), Not(Contains(v)));
  optimizer_->computeInitialGuess();
}

TEST_F(GeneralGraphOperations, RemoveVerticesLikeRemoveVertex) {
  auto single = g2o::internal::createOptimizerForTests();
  g2o::SparseOptimizer batch;
  for (g2o::SparseOptimizer* graph : {single.get(), &batch}) {
    for (int i = 0; i < 6; ++i) {
      auto v = std::make_shared<g2o::VertexSE2>();
      v->setId(i);
      graph->addVertex(v);
      if (i == 0) continue;
      auto e = std::make_shared<g2o::EdgeSE2>();
      e->setVertex(0, graph->vertex(i - 1));
      e->setVertex(1, v);
      graph->addEdge(e);
    }
    graph->initializeOptimization();
  }
  for (const int id : {1, 2}) single->removeVertex(single->vertex(id));

  // a vertex which is not in the graph is ignored
  auto other = std::make_shared<g2o::VertexSE2>();
  other->setId(4);
  EXPECT_EQ(0U, batch.removeVertices({other, nullptr}));
  EXPECT_THAT(batch.indexMapping(), SizeIs(6));
  EXPECT_EQ(2U,
            batch.removeVertices({batch.vertex(1), batch.vertex(2), other}));
  EXPECT_THAT(batch.vertices(), SizeIs(single->vertices().size()));
  EXPECT_THAT(batch.edges(), SizeIs(single->edges().size()));
  EXPECT_THAT(batch.indexMapping(), IsEmpty());
  EXPECT_THAT(single->indexMapping(), IsEmpty());
  for (const auto& id_v : batch.vertices())
    EXPECT_EQ(
        -1, std::static_pointer_cast<g2o::OptimizableGraph::Vertex>(id_v.second)
                ->hessianIndex());
}

namespace {
//! a chain of SE2 poses with consecutive IDs
void addChain(g2o::SparseOptimizer& graph, int firstId, int size) {
  for (int i = 0; i < size; ++i) {
    auto v = std::make_shared<g2o::VertexSE2>();
    v->setId(firstId + i);
    graph.addVertex(v);
    if (i == 0) continue;
    auto e = std::make_shared<g2o::EdgeSE2>();
    e->setVertex(0, graph.vertex(firstId + i - 1));
    e->setVertex(1, v);
    e->setMeasurement(g2o::SE2(i, 0, 0));
    graph.addEdge(e);
  }
}

std::vector<std::shared_ptr<g2o::OptimizableGraph::Edge>> edgesById(
    const g2o::SparseOptimizer& graph) {
  std::vector<std::shared_ptr<g2o::OptimizableGraph::Edge>> edges;
  for (const auto& e : graph.edges())
    edges.push_back(std::static_pointer_cast<g2o::OptimizableGraph::Edge>(e));
  std::sort(edges.begin(), edges.end(), g2o::OptimizableGraph::EdgeIDCompare());
  return edges;
}
}  // namespace

TEST(General, AddGraphAssignsNewEdgeIds) {
  g2o::SparseOptimizer graph;
  g2o::SparseOptimizer other;
  addChain(graph, 0, 10);
  addChain(other, 100, 10);
  const auto otherEdges = edgesById(other);
  other.initializeOptimization();

  EXPECT_TRUE(graph.addGraph(other));
  EXPECT_THAT(other.indexMapping(), IsEmpty());
  EXPECT_THAT(other.activeVertices(), IsEmpty());

  const auto edges = edgesById(graph);
  ASSERT_THAT(edges, SizeIs(18));
  for (size_t i = 0; i < edges.size(); ++i)
    EXPECT_EQ(static_cast<int64_t>(i), edges[i]->internalId());
  // the order of the added edges is preserved
  EXPECT_TRUE(std::equal(otherEdges.begin(), otherEdges.end(),
                         edges.begin() + 9, edges.end()));
  graph.initializeOptimization();
  for (const auto& e : edges)
    EXPECT_NE(graph.activeEdges().end(), graph.findActiveEdge(e.get()));

  // adding a graph to itself does not change anything
  EXPECT_TRUE(graph.addGraph(graph));
  EXPECT_THAT(graph.vertices(), SizeIs(20));
  EXPECT_THAT(graph.edges(), SizeIs(18));
}

TEST(General, AddGraphWithClashingIds) {
  g2o::SparseOptimizer graph;
  g2o::SparseOptimizer other;
  addChain(graph, 0, 3);
  addChain(other, 2, 3);
  EXPECT_FALSE(graph.addGraph(other));
  EXPECT_THAT(graph.vertices(), SizeIs(3));
  EXPECT_THAT(graph.edges(), SizeIs(2));
  EXPECT_THAT(other.vertices(), SizeIs(3));
  EXPECT_THAT(other.edges(), SizeIs(2));

  g2o::SparseOptimizer third;
  g2o::SparseOptimizer fourth;
  addChain(fourth, 10, 2);
  for (g2o::SparseOptimizer* g : {&third, &fourth}) {
    auto parameter = std::make_shared<g2o::ParameterSE2Offset>();
    parameter->setId(0);
    g->addParameter(parameter);
  }
  EXPECT_FALSE(third.addGraph(fourth));
  EXPECT_THAT(third.vertices(), IsEmpty());
  EXPECT_THAT(fourth.vertices(), SizeIs(2));
}

TEST_F(GeneralGraphOperations, PropagateTwice) {
  optimizer_->initializeOptimization();
  g2o::EstimatePropagatorCost cost(*optimizer_);
  g2o::EstimatePropagator propagator(*optimizer_);
  propagator.propagate(optimizer_->vertex(0), cost);
  const auto numVisited = propagator.visited().size();
  EXPECT_GT(numVisited, 1U);
  propagator.propagate(optimizer_->vertex(0), cost);
  EXPECT_THAT(propagator.visited(), SizeIs(numVisited));
}

TEST(General, AddEdgeWithMissingParameter) {
  auto optimizer = g2o::internal::createOptimizerForTests();
  auto pose = std::make_shared<g2o::VertexSE2>();
  pose->setId(0);
  auto point = std::make_shared<g2o::VertexPointXY>();
  point->setId(1);
  ASSERT_TRUE(optimizer->addVertex(pose));
  ASSERT_TRUE(optimizer->addVertex(point));

  auto e = std::make_shared<g2o::EdgeSE2PointXYOffset>();
  e->setVertex(0, pose);
  e->setVertex(1, point);
  e->setParameterId(0, 42);
  EXPECT_FALSE(optimizer->addEdge(e));
  EXPECT_THAT(optimizer->edges(), IsEmpty());
}

TEST(General, LoadIgnoresBlankLines) {
  std::stringstream input(
      "VERTEX_SE2 0 0 0 0\n  \r\nVERTEX_SE2 1 1 0 0\n"
      "EDGE_SE2 0 1 1 0 0 1 0 0 1 0 1\n \r\n"
      "PARAMS_SE2OFFSET 3 0 0 0\n \n\t\n");
  g2o::SparseOptimizer optimizer;
  EXPECT_TRUE(optimizer.load(input));
  EXPECT_THAT(optimizer.vertices(), SizeIs(2));
  EXPECT_THAT(optimizer.edges(), SizeIs(1));
  EXPECT_EQ(1U, optimizer.parameters().size());
}

TEST(General, LoadDataAndLevelOfSkippedElement) {
  // The type of the second edge is not known, the third one is truncated
  std::stringstream input(
      "VERTEX_SE2 0 0 0 0\nVERTEX_SE2 1 1 0 0\n"
      "EDGE_SE2 0 1 1 0 0 1 0 0 1 0 1\nVERTEX_TAG first 0 0 0 0 0 0\n"
      "UNKNOWN_EDGE 0 1 1\nVERTEX_TAG second 0 0 0 0 0 0\n"
      "G2O_EDGE_LEVEL 2\n"
      "EDGE_SE2 0 1 1 0\nVERTEX_TAG third 0 0 0 0 0 0\nG2O_EDGE_LEVEL 3\n");
  const std::optional<g2o::AbstractGraph> graph = g2o::IoG2O().load(input);
  ASSERT_TRUE(graph.has_value());
  EXPECT_THAT(graph->vertices(), SizeIs(2));
  EXPECT_THAT(graph->vertices().back().data, IsEmpty());
  ASSERT_THAT(graph->edges(), SizeIs(1));
  EXPECT_EQ(0, graph->edges().front().level);
  ASSERT_THAT(graph->edges().front().data, SizeIs(1));
  EXPECT_THAT(graph->edges().front().data.front().data, StartsWith("first"));
}

TEST(General, LoadIgnoresTruncatedParameter) {
  std::stringstream input("PARAMS_SE2OFFSET 3 0\nPARAMS_SE2OFFSET\n");
  g2o::SparseOptimizer optimizer;
  EXPECT_TRUE(optimizer.load(input));
  EXPECT_EQ(0U, optimizer.parameters().size());
}

TEST(General, SaveTextWithoutLoss) {
  const g2o::Vector3 estimate(456789.123456, 5432100.987654, 0.123456789);
  g2o::SparseOptimizer optimizer;
  auto v0 = std::make_shared<g2o::VertexSE2>();
  v0->setId(0);
  v0->setEstimate(g2o::SE2(estimate));
  auto v1 = std::make_shared<g2o::VertexSE2>();
  v1->setId(1);
  optimizer.addVertex(v0);
  optimizer.addVertex(v1);
  auto e = std::make_shared<g2o::EdgeSE2>();
  e->setVertex(0, v0);
  e->setVertex(1, v1);
  optimizer.addEdge(e);

  std::stringstream buffer;
  const auto precision = buffer.precision();
  ASSERT_TRUE(optimizer.save(buffer));
  EXPECT_EQ(precision, buffer.precision());

  g2o::SparseOptimizer loaded;
  ASSERT_TRUE(loaded.load(buffer));
  const auto v = std::static_pointer_cast<g2o::VertexSE2>(loaded.vertex(0));
  ASSERT_NE(nullptr, v);
  EXPECT_EQ(estimate, v->estimate().toVector());
}

#ifdef G2O_HAVE_JSON
TEST(General, LoadJsonWithWrongSizes) {
  const std::string vertices =
      R"({"graph":{"vertices":[{"tag":"VERTEX_SE2","id":0,"estimate":[0,0,0]},)"
      R"({"tag":"VERTEX_SE2","id":1,"estimate":[1,0,0]}],"edges":[)";
  for (const std::string edge :
       {R"("ids":[0,1],"measurement":[1],"information":[1,0,0,1,0,1])",
        R"("ids":[0,1],"measurement":[1,0,0],"information":[1])",
        R"("ids":[0],"measurement":[1,0,0],"information":[1,0,0,1,0,1])"}) {
    std::stringstream input(vertices + R"({"tag":"EDGE_SE2",)" + edge + "}]}}");
    g2o::SparseOptimizer optimizer;
    EXPECT_TRUE(optimizer.load(input, g2o::io::Format::kJson));
    EXPECT_THAT(optimizer.vertices(), SizeIs(2));
    EXPECT_THAT(optimizer.edges(), IsEmpty()) << edge;
  }
}
#endif
