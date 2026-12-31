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

#include "g2o/core/sparse_optimizer.h"

#include <algorithm>
#include <cassert>
#include <cstdlib>
#include <iostream>
#include <iterator>
#include <limits>
#include <memory>
#include <numeric>
#include <optional>
#include <string_view>
#include <typeinfo>
#include <unordered_map>
#include <unordered_set>
#include <utility>
#include <vector>

#include "Eigen/Core"

#include "g2o/config.h"  // IWYU pragma: keep
#include "g2o/core/batch_stats.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/estimate_propagator.h"
#include "g2o/core/hyper_graph.h"
#include "g2o/core/hyper_graph_action.h"
#include "g2o/core/jacobian_workspace.h"  // IWYU pragma: keep
#include "g2o/core/optimizable_graph.h"
#include "g2o/core/optimization_algorithm.h"
#include "g2o/core/robust_kernel.h"  // IWYU pragma: keep
#include "g2o/core/sparse_block_matrix.h"
#include "g2o/core/sparse_optimizer_terminate_action.h"
#include "g2o/stuff/logger.h"
#include "g2o/stuff/macros.h"
#include "g2o/stuff/timeutil.h"

#ifndef NDEBUG
namespace {
/**
 * tests whether there is a NaN in the array
 */
bool arrayHasNaN(const double* array, int size, int* nanIndex = 0) {
  for (int i = 0; i < size; ++i)
    if (std::isnan(array[i])) {
      if (nanIndex) *nanIndex = i;
      return true;
    }
  return false;
}
}  // namespace
#endif

namespace g2o {

SparseOptimizer::SparseOptimizer() : algorithm_(nullptr) {
  graphActions_.resize(static_cast<int>(ActionType::kAtNumElements));
}

SparseOptimizer::~SparseOptimizer() {
  G2OBatchStatistics::setGlobalStats(nullptr);
}

void SparseOptimizer::performComputeErrorActions() {
  // call the callbacks in case there is something registered
  HyperGraphActionSet& actions =
      graphActions_[static_cast<int>(ActionType::kAtComputeactiverror)];
  if (!actions.empty()) {
    HyperGraphAction::Parameters empty_params;
    for (const auto& action : actions) (*action)(*this, empty_params);
  }
}

void SparseOptimizer::computeActiveErrors() {
  performComputeErrorActions();

#ifdef G2O_OPENMP
#pragma omp parallel for default(shared) if (activeEdges_.size() > 50)
#endif
  for (auto& _activeEdge : activeEdges_) {
    OptimizableGraph::Edge* e = _activeEdge.get();
    e->computeError();
  }
  activeErrorsUpToDate_ = true;

#ifndef NDEBUG
  for (auto& activeEdge : activeEdges_) {
    OptimizableGraph::Edge* e = activeEdge.get();
    bool hasNan = arrayHasNaN(e->errorData(), e->dimension());
    if (hasNan) {
      G2O_WARN("computeActiveErrors(): found NaN in error for edge {}",
               static_cast<void*>(e));
    }
  }
#endif
}

void SparseOptimizer::computeActiveErrorsIfOutdated() {
  // outside of optimize() the estimates may have been changed at any time
  if (!optimizing_ || !activeErrorsUpToDate_) computeActiveErrors();
}

void SparseOptimizer::postIteration(int iter) {
  HyperGraphActionSet& actions = graphActions_[static_cast<int>(
      OptimizableGraph::ActionType::kAtPostiteration)];
  HyperGraphAction::ParametersIteration params(iter);
  for (const auto& action : actions) {
    (*action)(*this, params);
    // a derived class of the terminate action may change the estimates
    const HyperGraphAction& a = *action;
    if (typeid(a) != typeid(SparseOptimizerTerminateAction))
      activeErrorsUpToDate_ = false;
  }
}

double SparseOptimizer::activeChi2() const {
  double chi = 0.0;
  for (const auto& _activeEdge : activeEdges_) {
    const OptimizableGraph::Edge* e = _activeEdge.get();
    chi += e->chi2();
  }
  return chi;
}

double SparseOptimizer::activeRobustChi2() const {
  Vector3 rho;
  double chi = 0.0;
  for (const auto& _activeEdge : activeEdges_) {
    const OptimizableGraph::Edge* e = _activeEdge.get();
    if (e->robustKernel()) {
      e->robustKernel()->robustify(e->chi2(), rho);
      chi += rho[0];
    } else
      chi += e->chi2();
  }
  return chi;
}

void SparseOptimizer::printGraphSummary(std::ostream& os) const {
  const size_t nVertices = vertices().size();
  const size_t nEdges = edges().size();
  os << "Graph summary:\n";
  os << "  vertices: " << nVertices << "\n";
  os << "  edges: " << nEdges << "\n";

  if (nVertices > 0) {
    const int maxDim = maxDimension();
    int nPoses = 0;
    int nLandmarks = 0;
    std::unordered_set<int> levels;
    for (const auto& it : vertices()) {
      auto v = std::static_pointer_cast<OptimizableGraph::Vertex>(it.second);
      if (v->dimension() == maxDim)
        nPoses++;
      else
        nLandmarks++;
    }
    for (const auto& e : edges()) {
      auto* oe = static_cast<OptimizableGraph::Edge*>(e.get());
      if (oe) {
        levels.insert(oe->level());
      }
    }
    os << "  poses: " << nPoses << "\n";
    os << "  landmarks: " << nLandmarks << "\n";
    os << "  levels: " << levels.size() << "\n";
  }

  os << "  active vertices: " << activeVertices_.size() << "\n";
  os << "  active edges: " << activeEdges_.size() << "\n";
  if (!activeEdges_.empty()) {
    os << "  active chi2: " << activeChi2() << "\n";
    os << "  active robust chi2: " << activeRobustChi2() << "\n";
  }
  os << "  connected_components: " << numConnectedComponents() << "\n";
}

int SparseOptimizer::numConnectedComponents(int level) const {
  // union-find, the components are the trees of the forest
  std::unordered_map<const HyperGraph::Vertex*, size_t> index;
  index.reserve(vertices().size());
  for (const auto& it : vertices()) {
    index.emplace(it.second.get(), index.size());
  }
  std::vector<size_t> parent(index.size());
  std::iota(parent.begin(), parent.end(), 0);
  const auto find = [&parent](size_t i) {
    while (parent[i] != i) {
      parent[i] = parent[parent[i]];  // path halving
      i = parent[i];
    }
    return i;
  };

  size_t components = parent.size();
  for (const auto& e : edges()) {
    const auto* oe = static_cast<const OptimizableGraph::Edge*>(e.get());
    if (oe->level() != level || oe->numUndefinedVertices()) continue;
    std::optional<size_t> first;
    for (const auto& v : oe->vertices()) {
      const auto it = index.find(v.get());
      if (it == index.end()) continue;  // not part of the graph
      const size_t root = find(it->second);
      if (!first) {
        first = root;
      } else if (const size_t other = find(*first); other != root) {
        parent[root] = other;
        --components;
      }
    }
  }
  return static_cast<int>(components);
}

bool SparseOptimizer::isConnected(int level) const {
  return numConnectedComponents(level) <= 1;
}

std::shared_ptr<OptimizableGraph::Vertex> SparseOptimizer::findGauge() {
  if (vertices().empty()) return nullptr;

  const int maxDim = maxDimension();

  std::shared_ptr<OptimizableGraph::Vertex> rut;
  for (auto& it : vertices()) {
    auto* v = static_cast<OptimizableGraph::Vertex*>(it.second.get());
    if (v->dimension() == maxDim) {
      rut = std::static_pointer_cast<OptimizableGraph::Vertex>(it.second);
      break;
    }
  }
  return rut;
}

bool SparseOptimizer::gaugeFreedom() {
  if (vertices().empty()) return false;

  const int maxDim = maxDimension();

  auto vertex_id_edge_lookup = createVertexEdgeLookup();

  for (auto& it : vertices()) {
    auto* v = static_cast<OptimizableGraph::Vertex*>(it.second.get());
    if (v->dimension() == maxDim) {
      // test for fixed vertex
      if (v->fixed()) {
        return false;
      }
      // test for full dimension prior
      auto v_edges = vertex_id_edge_lookup.lookup(v->id());
      if (!v_edges.second) {
        G2O_CRITICAL("Vertex {} not found for edges lookup", v->id());
        continue;
      }
      for (const auto& eit : v_edges.first->second) {
        auto e = std::static_pointer_cast<OptimizableGraph::Edge>(eit);
        if (e->vertices().size() == 1 && e->dimension() == maxDim) return false;
      }
    }
  }
  return true;
}

bool SparseOptimizer::buildIndexMapping(
    SparseOptimizer::VertexContainer& vlist) {
  if (vlist.empty()) {
    ivMap_.clear();
    return false;
  }

  ivMap_.resize(vlist.size());
  size_t i = 0;
  for (int k = 0; k < 2; k++) {
    const bool expected_marginalized = k != 0;
    for (auto& it : vlist) {
      OptimizableGraph::Vertex* v = it.get();
      if (v->fixed()) {
        v->setHessianIndex(-1);
        continue;
      }
      if (v->marginalized() != expected_marginalized) {
        continue;
      }
      v->setHessianIndex(i);
      ivMap_[i] = v;
      ++i;
    }
  }
  ivMap_.resize(i);
  return true;
}

void SparseOptimizer::clearIndexMapping() {
  for (auto& i : ivMap_) {
    i->setHessianIndex(-1);
    i = nullptr;
  }
}

bool SparseOptimizer::initializeOptimization(int level) {
  HyperGraph::EdgeSet edges_to_optimize;
  for (const auto& e : edges()) {
    auto* ee = static_cast<OptimizableGraph::Edge*>(e.get());
    if (!ee) continue;
    if (level < 0 || ee->level() == level) {
      edges_to_optimize.insert(e);
    }
  }
  return initializeOptimization(edges_to_optimize);
}

bool SparseOptimizer::initializeOptimization(HyperGraph::VertexSet& vset,
                                             int level) {
  if (edges().empty()) {
    G2O_WARN("Attempt to initialize an empty graph");
    return false;
  }
  preIteration(-1);
  bool workspaceAllocated = jacobianWorkspace_.allocate();
  if (!workspaceAllocated) {
    G2O_ERROR("Error while allocating memory for the Jacobians");
    return false;
  }
  activeErrorsUpToDate_ = false;
  clearIndexMapping();
  auto vertex_id_edge_lookup = createVertexEdgeLookup();
  activeVertices_.clear();
  activeVertices_.reserve(vset.size());
  activeEdges_.clear();
  EdgeSet auxEdgeSet;  // temporary structure to avoid duplicates
  for (const auto& h_vertex : vset) {
    auto v_edges_it = vertex_id_edge_lookup.lookup(h_vertex->id());
    if (!v_edges_it.second) {
      G2O_CRITICAL("Vertex {} not found in edges lookup", h_vertex->id());
      continue;
    }
    // count if there are edges in that level. If not remove from the pool
    int levelEdges = 0;
    for (const auto& vEdge : v_edges_it.first->second) {
      auto e = std::static_pointer_cast<OptimizableGraph::Edge>(vEdge);
      if (level < 0 || e->level() == level) {
        bool allVerticesOK = true;
        for (const auto& vit : e->vertices()) {
          if (vset.count(vit) == 0) {
            allVerticesOK = false;
            break;
          }
        }
        if (allVerticesOK && !e->allVerticesFixed()) {
          auxEdgeSet.insert(e);
          levelEdges++;
        }
      }
    }
    if (levelEdges == 0) continue;
    activeVertices_.emplace_back(std::static_pointer_cast<Vertex>(h_vertex));

    // test for NANs in the current estimate if we are debugging
#ifndef NDEBUG
    {
      auto* v = static_cast<OptimizableGraph::Vertex*>(h_vertex.get());
      int estimateDim = v->estimateDimension();
      if (estimateDim > 0) {
        VectorX estimateData(estimateDim);
        if (v->getEstimateData(estimateData.data())) {
          int k;
          bool hasNan = arrayHasNaN(estimateData.data(), estimateDim, &k);
          if (hasNan)
            G2O_WARN("Vertex {} contains a nan entry at index {}", v->id(), k);
        }
      }
    }
#endif
  }

  activeEdges_.reserve(auxEdgeSet.size());
  for (const auto& e : auxEdgeSet)
    activeEdges_.emplace_back(std::static_pointer_cast<Edge>(e));

  sortVectorContainers();
  bool indexMappingStatus = buildIndexMapping(activeVertices_);
  postIteration(-1);
  return indexMappingStatus;
}

bool SparseOptimizer::initializeOptimization(HyperGraph::EdgeSet& eset) {
  preIteration(-1);
  bool workspaceAllocated = jacobianWorkspace_.allocate();
  if (!workspaceAllocated) {
    G2O_ERROR("Error while allocating memory for the Jacobians");
    return false;
  }
  activeErrorsUpToDate_ = false;
  clearIndexMapping();
  activeVertices_.clear();
  activeEdges_.clear();
  activeEdges_.reserve(eset.size());
  VertexSet auxVertexSet;  // temporary structure to avoid duplicates
  for (const auto& it : eset) {
    auto* e = static_cast<OptimizableGraph::Edge*>(it.get());
    if (e->numUndefinedVertices()) continue;
    // edges between fixed vertices do not take part in the optimization. Their
    // error is constant, compute it once for chi2() of the graph.
    if (e->allVerticesFixed()) {
      e->computeError();
      continue;
    }
    for (auto& vit : e->vertices()) {
      auxVertexSet.insert(vit);
    }
    activeEdges_.emplace_back(std::static_pointer_cast<Edge>(it));
  }

  activeVertices_.reserve(auxVertexSet.size());
  for (const auto& v : auxVertexSet)
    activeVertices_.emplace_back(std::static_pointer_cast<Vertex>(v));

  sortVectorContainers();
  bool indexMappingStatus = buildIndexMapping(activeVertices_);
  postIteration(-1);
  return indexMappingStatus;
}

void SparseOptimizer::computeInitialGuess() {
  EstimatePropagatorCost costFunction(*this);
  computeInitialGuess(costFunction);
}

void SparseOptimizer::computeInitialGuess(
    EstimatePropagatorCostBase& propagator) {
  activeErrorsUpToDate_ = false;
  OptimizableGraph::VertexSet emptySet;
  std::unordered_set<Vertex*> backupVertices;
  auto vertex_id_edge_lookup = createVertexEdgeLookup();
  OptimizableGraph::VertexSet fixedVertices;  // these are the root nodes where
                                              // to start the initialization
  for (auto& e : activeEdges_) {
    for (size_t i = 0; i < e->vertices().size(); ++i) {
      auto v = std::static_pointer_cast<OptimizableGraph::Vertex>(e->vertex(i));
      if (!v) continue;
      if (v->fixed())
        fixedVertices.insert(v);
      else {  // check for having a prior which is able to fully initialize a
              // vertex

        auto v_edges_it = vertex_id_edge_lookup.lookup(v->id());
        if (!v_edges_it.second) {
          G2O_CRITICAL("Vertex {} not found in edges lookup", v->id());
          continue;
        }

        for (const auto& h_edge : v_edges_it.first->second) {
          auto vedge = std::static_pointer_cast<OptimizableGraph::Edge>(h_edge);
          if (vedge->vertices().size() == 1 &&
              findActiveEdge(vedge.get()) != activeEdges_.end() &&
              vedge->initialEstimatePossible(emptySet, v.get()) > 0.) {
            vedge->initialEstimate(emptySet, v.get());
            fixedVertices.insert(v);
          }
        }
      }
      if (v->hessianIndex() == -1) {
        auto foundIt = backupVertices.find(v.get());
        if (foundIt == backupVertices.end()) {
          v->push();
          backupVertices.insert(v.get());
        }
      }
    }
  }

  EstimatePropagator estimatePropagator(*this);
  estimatePropagator.propagate(fixedVertices, propagator);

  // restoring the vertices that should not be initialized
  for (auto* v : backupVertices) {
    v->pop();
  }
  if (verbose()) {
    computeActiveErrors();
    std::cerr << "iteration= -1\t chi2= " << activeChi2() << "\t time= 0.0"
              << "\t cumTime= 0.0"
              << "\t (using initial guess from " << propagator.name() << ")\n";
  }
}

int SparseOptimizer::optimize(int iterations, bool online) {
  if (algorithm_ == nullptr) {
    G2O_WARN(
        "No optimization algorithm set, maybe forgot to call "
        "setAlgorithm()");
    return -1;
  }

  if (ivMap_.empty()) {
    G2O_WARN(
        "0 vertices to optimize, either all vertices are fixed or "
        "initializeOptimization() was not called");
    return -1;
  }

  internalStopFlag_ = false;  // a former request does not affect this run
  const internal::ScopeExit restoreOptimizing(
      [this, previous = optimizing_] { optimizing_ = previous; });
  optimizing_ = true;
  int cjIterations = 0;
  double cumTime = 0;
  bool ok = true;

  ok = algorithm_->init(online);
  if (!ok) {
    G2O_ERROR("Error while initializing");
    return -1;
  }

  // one entry per iteration which is run, reserved to keep the pointers valid
  batchStatistics_.clear();
  if (computeBatchStatistics_)
    batchStatistics_.reserve((std::max)(iterations, 0));
  // do not leave the global pointer referring to our statistics
  const internal::ScopeExit resetStatistics([this] {
    if (computeBatchStatistics_) G2OBatchStatistics::setGlobalStats(nullptr);
  });

  OptimizationAlgorithm::SolverResult result = OptimizationAlgorithm::kOk;
  for (int i = 0; i < iterations && !terminate() && ok; i++) {
    preIteration(i);

    G2OBatchStatistics* currentStatistics = nullptr;
    if (computeBatchStatistics_) {
      G2OBatchStatistics& cstat = batchStatistics_.emplace_back();
      currentStatistics = &cstat;
      G2OBatchStatistics::setGlobalStats(&cstat);
      cstat.iteration = i;
      cstat.numEdges = activeEdges_.size();
      cstat.numVertices = activeVertices_.size();
    }

    double ts = get_monotonic_time();
    activeErrorsUpToDate_ = false;
    result = algorithm_->solve(i, online);
    ok = (result == OptimizationAlgorithm::kOk);
    if (!algorithm_->tracksActiveErrors()) activeErrorsUpToDate_ = false;

    if (computeBatchStatistics_ && currentStatistics) {
      computeActiveErrorsIfOutdated();
      currentStatistics->chi2 = activeRobustChi2();
      currentStatistics->timeIteration = get_monotonic_time() - ts;
    }

    if (verbose()) {
      double dts = get_monotonic_time() - ts;
      cumTime += dts;
      computeActiveErrorsIfOutdated();
      std::cerr << "iteration= " << i
                << "\t chi2= " << FIXED(activeRobustChi2())
                << "\t time= " << dts << "\t cumTime= " << cumTime
                << "\t edges= " << activeEdges_.size();
      algorithm_->printVerbose(std::cerr);
      std::cerr << '\n';
    }
    ++cjIterations;
    postIteration(i);
  }
  if (result == OptimizationAlgorithm::kFail) {
    return 0;
  }
  return cjIterations;
}

void SparseOptimizer::update(double* update) {
  activeErrorsUpToDate_ = false;
  // update the graph by calling oplus on the vertices
  VectorX::MapType updateMap(nullptr, 42);
  for (auto* v : ivMap_) {
#ifndef NDEBUG
    bool hasNan = arrayHasNaN(update, v->dimension());
    if (hasNan) G2O_WARN("Update contains a nan for vertex {}", v->id());
#endif
    new (&updateMap) VectorX::MapType(update, v->dimension());
    v->oplus(updateMap);
    update += v->dimension();
  }
}

void SparseOptimizer::setComputeBatchStatistics(bool computeBatchStatistics) {
  if (computeBatchStatistics_ && !computeBatchStatistics) {
    G2OBatchStatistics::setGlobalStats(nullptr);
    batchStatistics_.clear();
  }
  computeBatchStatistics_ = computeBatchStatistics;
}

namespace {
//! sort a container whose first elements up to numSorted are already sorted
template <typename Container, typename Compare>
void sortAppended(Container& container, size_t numSorted, Compare compare) {
  const auto middle = container.begin() + numSorted;
  std::sort(middle, container.end(), compare);
  if (middle == container.begin() || middle == container.end()) return;
  if (compare(*middle, *std::prev(middle)))
    std::inplace_merge(container.begin(), middle, container.end(), compare);
}
}  // namespace

bool SparseOptimizer::updateInitialization(HyperGraph::VertexSet& vset,
                                           HyperGraph::EdgeSet& eset) {
  activeErrorsUpToDate_ = false;
  const size_t numVertices = activeVertices_.size();
  const size_t numEdges = activeEdges_.size();
  HyperGraph::VertexContainer newVertices;
  newVertices.reserve(vset.size());
  activeVertices_.reserve(activeVertices_.size() + vset.size());
  activeEdges_.reserve(activeEdges_.size() + eset.size());
  HyperGraph::EdgeSet completeEdges;  // ignore edges missing a vertex
  for (const auto& it : eset) {
    auto e = std::static_pointer_cast<OptimizableGraph::Edge>(it);
    if (e->numUndefinedVertices()) continue;
    completeEdges.insert(it);
    if (!e->allVerticesFixed()) activeEdges_.push_back(e);
  }

  // update the index mapping
  size_t next = ivMap_.size();
  bool hasMarginalized = false;
  for (const auto& it : vset) {
    auto v = std::static_pointer_cast<OptimizableGraph::Vertex>(it);
    if (!v->fixed()) {
      hasMarginalized = hasMarginalized || v->marginalized();
      v->setHessianIndex(next);
      ivMap_.push_back(v.get());
      newVertices.push_back(v);
      activeVertices_.push_back(v);
      next++;
    } else {
      v->setHessianIndex(-1);
    }
  }
  // keep the order, which is required by findActiveVertex() / findActiveEdge()
  sortAppended(activeVertices_, numVertices, VertexIDCompare());
  sortAppended(activeEdges_, numEdges, EdgeIDCompare());

  if (newVertices.size() != vset.size()) {
    G2O_ERROR("something went wrong, size mismatch {} != {}", vset.size(),
              newVertices.size());
  }
  if (algorithm_ == nullptr) {
    G2O_WARN(
        "No optimization algorithm set, maybe forgot to call "
        "setAlgorithm()");
    return false;
  }

  // marginalized vertices are not supported, the algorithm has to know them to
  // release its structure
  return algorithm_->updateStructure(newVertices, completeEdges) &&
         !hasMarginalized;
}

void SparseOptimizer::sortVectorContainers() {
  // sort vector structures to get deterministic ordering based on IDs
  sort(activeVertices_.begin(), activeVertices_.end(), VertexIDCompare());
  sort(activeEdges_.begin(), activeEdges_.end(), EdgeIDCompare());
}

void SparseOptimizer::clear() {
  activeErrorsUpToDate_ = false;
  ivMap_.clear();
  activeVertices_.clear();
  activeEdges_.clear();
  OptimizableGraph::clear();
}

SparseOptimizer::VertexContainer::const_iterator
SparseOptimizer::findActiveVertex(const OptimizableGraph::Vertex* v) const {
  auto lower = lower_bound(activeVertices_.begin(), activeVertices_.end(), v,
                           VertexIDCompare());
  if (lower == activeVertices_.end()) return activeVertices_.end();
  if (lower->get() == v) return lower;
  return activeVertices_.end();
}

SparseOptimizer::EdgeContainer::const_iterator SparseOptimizer::findActiveEdge(
    const OptimizableGraph::Edge* e) const {
  auto lower =
      lower_bound(activeEdges_.begin(), activeEdges_.end(), e, EdgeIDCompare());
  if (lower == activeEdges_.end()) return activeEdges_.end();
  if (lower->get() == e) return lower;
  return activeEdges_.end();
}

void SparseOptimizer::push(SparseOptimizer::VertexContainer& vlist) {
  for (auto& it : vlist) it->push();
}

void SparseOptimizer::pop(SparseOptimizer::VertexContainer& vlist) {
  activeErrorsUpToDate_ = false;
  for (auto& it : vlist) it->pop();
}

void SparseOptimizer::push(HyperGraph::VertexSet& vlist) {
  OptimizableGraph::push(vlist);
}

void SparseOptimizer::pop(HyperGraph::VertexSet& vlist) {
  activeErrorsUpToDate_ = false;
  OptimizableGraph::pop(vlist);
}

void SparseOptimizer::discardTop(SparseOptimizer::VertexContainer& vlist) {
  for (auto& it : vlist) it->discardTop();
}

void SparseOptimizer::setVerbose(bool verbose) { verbose_ = verbose; }

void SparseOptimizer::setAlgorithm(
    const std::shared_ptr<OptimizationAlgorithm>& algorithm) {
  if (algorithm_)  // reset the optimizer for the formerly used solver
    algorithm_->setOptimizer(nullptr);

  algorithm_ = algorithm;

  if (algorithm_) algorithm_->setOptimizer(this);
}

bool SparseOptimizer::computeMarginals(
    SparseBlockMatrix<MatrixX>& spinv,
    const std::vector<std::pair<int, int> >& blockIndices) {
  if (algorithm_ == nullptr) {
    G2O_WARN(
        "No optimization algorithm set, maybe forgot to call "
        "setAlgorithm()");
    return false;
  }

  // the statistics of the marginals are added to the last iteration
  G2OBatchStatistics* previousStatistics = G2OBatchStatistics::globalStats();
  const internal::ScopeExit restoreStatistics([previousStatistics] {
    G2OBatchStatistics::setGlobalStats(previousStatistics);
  });
  if (computeBatchStatistics_ && !batchStatistics_.empty())
    G2OBatchStatistics::setGlobalStats(&batchStatistics_.back());

  return algorithm_->computeMarginals(spinv, blockIndices);
}

bool SparseOptimizer::computeMarginals(SparseBlockMatrix<MatrixX>& spinv,
                                       const Vertex* vertex) {
  if (vertex->hessianIndex() < 0) {
    return false;
  }
  std::vector<std::pair<int, int> > index{
      std::make_pair(vertex->hessianIndex(), vertex->hessianIndex())};
  return computeMarginals(spinv, index);
}

bool SparseOptimizer::computeMarginals(SparseBlockMatrix<MatrixX>& spinv,
                                       const VertexContainer& vertices) {
  std::vector<std::pair<int, int> > indices;
  indices.reserve(vertices.size());
  for (const auto& vertex : vertices) {
    indices.emplace_back(vertex->hessianIndex(), vertex->hessianIndex());
  }
  return computeMarginals(spinv, indices);
}

void SparseOptimizer::setForceStopFlag(std::atomic<bool>* flag) {
  forceStopFlag_ = flag;
}

void SparseOptimizer::setForceStop(bool stop) {
  if (forceStopFlag_)
    *forceStopFlag_ = stop;
  else
    internalStopFlag_ = stop;
}

bool SparseOptimizer::removeVertex(
    const std::shared_ptr<HyperGraph::Vertex>& v) {
  activeErrorsUpToDate_ = false;
  auto* vv = static_cast<OptimizableGraph::Vertex*>(v.get());
  if (vv->hessianIndex() >= 0) {
    clearIndexMapping();
    ivMap_.clear();
  }
  return OptimizableGraph::removeVertex(v);
}

size_t SparseOptimizer::removeVertices(const HyperGraph::VertexSet& vertices) {
  activeErrorsUpToDate_ = false;
  for (const auto& v : vertices) {
    if (!v || vertex(v->id()) != v) continue;
    if (static_cast<OptimizableGraph::Vertex*>(v.get())->hessianIndex() < 0)
      continue;
    clearIndexMapping();
    ivMap_.clear();
    break;
  }
  return OptimizableGraph::removeVertices(vertices);
}

bool SparseOptimizer::addComputeErrorAction(
    const std::shared_ptr<HyperGraphAction>& action) {
  std::pair<HyperGraphActionSet::iterator, bool> insertResult =
      graphActions_[static_cast<int>(ActionType::kAtComputeactiverror)].insert(
          action);
  return insertResult.second;
}

bool SparseOptimizer::removeComputeErrorAction(
    const std::shared_ptr<HyperGraphAction>& action) {
  return graphActions_[static_cast<int>(ActionType::kAtComputeactiverror)]
             .erase(action) > 0;
}

void SparseOptimizer::push() { push(activeVertices_); }

void SparseOptimizer::pop() { pop(activeVertices_); }

void SparseOptimizer::discardTop() { discardTop(activeVertices_); }

}  // namespace g2o
