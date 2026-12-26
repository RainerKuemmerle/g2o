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

#ifndef G2O_ESTIMATE_PROPAGATOR_H
#define G2O_ESTIMATE_PROPAGATOR_H

#include <cstddef>
#include <limits>
#include <map>
#include <memory>
#include <string_view>
#include <unordered_map>

#include "g2o/core/g2o_core_api.h"
#include "g2o/core/optimizable_graph.h"

namespace g2o {
class SparseOptimizer;

class G2O_CORE_API EstimatePropagatorCostBase {
 public:
  virtual ~EstimatePropagatorCostBase() = default;
  virtual double operator()(OptimizableGraph::Edge* edge,
                            const OptimizableGraph::VertexSet& from,
                            OptimizableGraph::Vertex* to) const = 0;
  [[nodiscard]] virtual std::string_view name() const = 0;
};

/**
 * \brief cost for traversing along active edges in the SparseOptimizer
 *
 * You may derive an own one, if necessary. Here, we return
 * initialEstimatePossible(from, to) as cost for the edge.
 */
class G2O_CORE_API EstimatePropagatorCost : public EstimatePropagatorCostBase {
 public:
  explicit EstimatePropagatorCost(const SparseOptimizer& graph);
  double operator()(OptimizableGraph::Edge* edge,
                    const OptimizableGraph::VertexSet& from,
                    OptimizableGraph::Vertex* to) const override;
  [[nodiscard]] std::string_view name() const override {
    return "spanning tree";
  }

 protected:
  const SparseOptimizer& graph_;
};

/**
 * \brief cost for traversing only odometry edges.
 *
 * Initialize your graph along odometry edges. An odometry edge is assumed to
 * connect vertices whose IDs only differs by one.
 */
class G2O_CORE_API EstimatePropagatorCostOdometry
    : public EstimatePropagatorCostBase {
 public:
  explicit EstimatePropagatorCostOdometry(const SparseOptimizer& graph);
  double operator()(OptimizableGraph::Edge* edge,
                    const OptimizableGraph::VertexSet& from,
                    OptimizableGraph::Vertex* to) const override;
  [[nodiscard]] std::string_view name() const override { return "odometry"; }

 protected:
  const SparseOptimizer& graph_;
};

/**
 * \brief propagation of an initial guess
 */
class G2O_CORE_API EstimatePropagator {
 public:
  virtual ~EstimatePropagator() = default;
  /**
   * \brief Applying the action for propagating.
   *
   * You may derive an own one, if necessary. The default is to call
   * initialEstimate(from, to) for the edge.
   */
  struct G2O_CORE_API PropagateAction {
    virtual ~PropagateAction() = default;
    virtual void operator()(OptimizableGraph::Edge* e,
                            const OptimizableGraph::VertexSet& from,
                            OptimizableGraph::Vertex* to) const {
      if (!to->fixed()) e->initialEstimate(from, to);
    }
  };

  class AdjacencyMapEntry;

  /**
   * \brief priority queue for AdjacencyMapEntry
   */
  class G2O_CORE_API PriorityQueue
      : public std::multimap<double, AdjacencyMapEntry*> {
   public:
    void push(AdjacencyMapEntry* entry);
    AdjacencyMapEntry* pop();
  };

  /**
   * \brief data structure for loopuk during Dijkstra
   */
  class G2O_CORE_API AdjacencyMapEntry {
   public:
    friend class EstimatePropagator;
    friend class PriorityQueue;
    AdjacencyMapEntry();
    void reset();
    [[nodiscard]] std::shared_ptr<OptimizableGraph::Vertex> child() const {
      return child_;
    }
    [[nodiscard]] const OptimizableGraph::VertexSet& parent() const {
      return parent_;
    }
    [[nodiscard]] std::shared_ptr<OptimizableGraph::Edge> edge() const {
      return edge_;
    }
    [[nodiscard]] double distance() const { return distance_; }
    [[nodiscard]] int frontierLevel() const { return frontierLevel_; }

   protected:
    std::shared_ptr<OptimizableGraph::Vertex> child_;
    OptimizableGraph::VertexSet parent_;
    std::shared_ptr<OptimizableGraph::Edge> edge_;
    double distance_;
    int frontierLevel_;

   private:  // for PriorityQueue
    bool inQueue_;
    PriorityQueue::iterator queueIt_;
  };

  /**
   * \brief hash function for a vertex
   */
  class G2O_CORE_API VertexIDHashFunction {
   public:
    size_t operator()(
        const std::shared_ptr<OptimizableGraph::Vertex>& v) const {
      return v->id();
    }
  };

  using AdjacencyMap =
      std::unordered_map<std::shared_ptr<OptimizableGraph::Vertex>,
                         AdjacencyMapEntry, VertexIDHashFunction>;

  //! the graph has to outlive this object
  explicit EstimatePropagator(OptimizableGraph& g);
  OptimizableGraph::VertexSet& visited() { return visited_; }
  AdjacencyMap& adjacencyMap() { return adjacencyMap_; }
  OptimizableGraph& graph() { return graph_; }

  /**
   * propagate an initial guess starting from v. The function computes a
   * spanning tree whereas the cost for each edge is determined by calling
   * cost() and the action applied to each vertex is action().
   */
  void propagate(
      const std::shared_ptr<OptimizableGraph::Vertex>& v,
      const EstimatePropagatorCostBase& cost,
      const EstimatePropagator::PropagateAction& action = PropagateAction(),
      double maxDistance = std::numeric_limits<double>::max(),
      double maxEdgeCost = std::numeric_limits<double>::max());

  /**
   * same as above but starting to propagate from a set of vertices instead of
   * just a single one.
   */
  void propagate(
      OptimizableGraph::VertexSet& vset, const EstimatePropagatorCostBase& cost,
      const EstimatePropagator::PropagateAction& action = PropagateAction(),
      double maxDistance = std::numeric_limits<double>::max(),
      double maxEdgeCost = std::numeric_limits<double>::max());

 protected:
  void reset();

  AdjacencyMap adjacencyMap_;
  OptimizableGraph::VertexSet visited_;
  OptimizableGraph& graph_;
};

}  // namespace g2o
#endif
