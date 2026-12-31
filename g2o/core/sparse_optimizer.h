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

#ifndef G2O_GRAPH_OPTIMIZER_CHOL_H_
#define G2O_GRAPH_OPTIMIZER_CHOL_H_

#include <atomic>
#include <cstddef>
#include <memory>
#include <ostream>
#include <utility>
#include <vector>

#include "g2o/core/batch_stats.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/g2o_core_api.h"
#include "g2o/core/hyper_graph.h"
#include "g2o/core/optimizable_graph.h"
#include "g2o/core/sparse_block_matrix.h"
#include "g2o/stuff/macros.h"

namespace g2o {

// forward declaration
class OptimizationAlgorithm;
class EstimatePropagatorCostBase;
class HyperGraphAction;

class G2O_CORE_API SparseOptimizer : public OptimizableGraph {
 public:
  enum class G2O_CORE_API ActionType : std::uint8_t {
    kAtComputeactiverror =
        static_cast<std::uint8_t>(OptimizableGraph::ActionType::kAtNumElements),
    kAtNumElements,  // keep as last element
  };

  friend class ActivePathCostFunction;

  // Attention: _solver & _statistics is own by SparseOptimizer and will be
  // deleted in its destructor.
  SparseOptimizer();
  ~SparseOptimizer() override;

  // new interface for the optimizer
  // the old functions will be dropped
  /**
   * Initializes the structures for optimizing a portion of the graph specified
   * by a subset of edges. Before calling it be sure to invoke marginalized()
   * and fixed() to the vertices you want to include in the schur complement or
   * to set as fixed during the optimization. Edges whose vertices are all fixed
   * are not active, i.e., they are not part of activeChi2(). This holds for all
   * variants of initializeOptimization().
   * @param eset: the subgraph to be optimized.
   * @returns false if somethings goes wrong
   */
  virtual bool initializeOptimization(HyperGraph::EdgeSet& eset);

  /**
   * Initializes the structures for optimizing a portion of the graph specified
   * by a subset of vertices. Before calling it be sure to invoke marginalized()
   * and fixed() to the vertices you want to include in the schur complement or
   * to set as fixed during the optimization.
   * @param vset: the subgraph to be optimized.
   * @param level: is the level (in multilevel optimization)
   * @returns false if somethings goes wrong
   */
  virtual bool initializeOptimization(HyperGraph::VertexSet& vset,
                                      int level = 0);

  /**
   * Initializes the structures for optimizing the whole graph.
   * Before calling it be sure to invoke marginalized() and fixed() to the
   * vertices you want to include in the schur complement or to set as fixed
   * during the optimization.
   * @param level: is the level (in multilevel optimization)
   * @returns false if somethings goes wrong
   */
  virtual bool initializeOptimization(int level = 0);

  /**
   * HACK updating the internal structures for online processing
   * @returns false if the update is not supported, e.g., for adding a
   * marginalized vertex. Call initializeOptimization() in this case.
   */
  virtual bool updateInitialization(HyperGraph::VertexSet& vset,
                                    HyperGraph::EdgeSet& eset);

  /**
   * Propagates an initial guess from the vertex specified as origin.
   * It should be called after initializeOptimization(...), as it relies on the
   * _activeVertices/_edges structures. It constructs a set of trees starting
   * from the nodes in the graph which are fixed and eligible for preforming
   * optimization. The trees are constructed by utlizing a cost-function
   * specified.
   * @param costFunction: the cost function used
   * @patam maxDistance: the distance where to stop the search
   */
  virtual void computeInitialGuess();

  /**
   * Same as above but using a specific propagator
   */
  virtual void computeInitialGuess(EstimatePropagatorCostBase& propagator);

  /**
   * starts one optimization run given the current configuration of the graph,
   * and the current settings stored in the class instance.
   * It can be called only after initializeOptimization
   */
  int optimize(int iterations, bool online = false) override;

  /**
   * computes the blocks of the inverse of the specified pattern.
   * the pattern is given via pairs <row, col> of the blocks in the hessian
   * @param blockIndices: the pattern
   * @param spinv: the sparse block matrix with the result
   * @returns false if the operation is not supported by the solver, fails, or
   * a covariance is not finite. The content of spinv is unspecified then.
   */
  bool computeMarginals(SparseBlockMatrix<MatrixX>& spinv,
                        const std::vector<std::pair<int, int> >& blockIndices);

  /**
   * computes the inverse of the specified vertex.
   * @param vertex: the vertex whose state is to be marginalised
   * @param spinv: the sparse block matrix with the result
   * @returns false if the operation is not supported by the solver, fails, or
   * a covariance is not finite. The content of spinv is unspecified then.
   */
  bool computeMarginals(SparseBlockMatrix<MatrixX>& spinv,
                        const Vertex* vertex);

  /**
   * computes the inverse of the set specified vertices, assembled into a single
   * covariance matrix.
   * @param vertex: the pattern
   * @param spinv: the sparse block matrix with the result
   * @returns false if the operation is not supported by the solver, fails, or
   * a covariance is not finite. The content of spinv is unspecified then.
   */
  bool computeMarginals(SparseBlockMatrix<MatrixX>& spinv,
                        const VertexContainer& vertices);

  //! finds a gauge in the graph to remove the undefined dof.
  // The gauge should be fixed() and then the optimization can work (if no
  // additional dof are in the system. The default implementation returns a node
  // with maximum dimension.
  virtual std::shared_ptr<OptimizableGraph::Vertex> findGauge();

  bool gaugeFreedom();

  /**returns the cached chi2 of the active portion of the graph*/
  double activeChi2() const;
  /**
   * returns the cached chi2 of the active portion of the graph.
   * In contrast to activeChi2() this functions considers the weighting
   * of the error according to the robustification of the error functions.
   */
  double activeRobustChi2() const;

  /**
   * Print a short summary of the currently loaded graph.
   */
  void printGraphSummary(std::ostream& os = std::cout) const;

  /**
   * Returns the number of connected components in the graph.
   * Only edges with the specified level are considered.
   */
  int numConnectedComponents(int level = 0) const;

  /**
   * Returns true if the graph is fully connected.
   * Only edges with the specified level are considered.
   */
  bool isConnected(int level = 0) const;

  //! verbose information during optimization
  bool verbose() const { return verbose_; }
  void setVerbose(bool verbose);

  /**
   * sets a variable checked at every iteration to force a user stop. The
   * iteration exits when the variable is true. The variable is not owned by the
   * optimizer and may be modified by another thread or a signal handler.
   */
  void setForceStopFlag(std::atomic<bool>* flag);
  std::atomic<bool>* forceStopFlag() const { return forceStopFlag_; };

  /**
   * request to stop or to continue iterating, e.g., from within an action. Sets
   * the external flag, if given. Otherwise, a flag owned by the optimizer is
   * set, which is reset when calling optimize().
   */
  void setForceStop(bool stop);

  //! return the state of the external stop flag, if given. Otherwise, whether
  //! stopping was requested by setForceStop().
  bool terminate() const {
    return forceStopFlag_ ? forceStopFlag_->load() : internalStopFlag_.load();
  }

  //! the index mapping of the vertices
  const VertexContainerRaw& indexMapping() const { return ivMap_; }
  //! the vertices active in the current optimization
  const VertexContainer& activeVertices() const { return activeVertices_; }
  //! the edges active in the current optimization
  const EdgeContainer& activeEdges() const { return activeEdges_; }

  /**
   * Remove a vertex. If the vertex is contained in the currently active set
   * of vertices, then the internal temporary structures are cleaned, e.g., the
   * index mapping is erased. In case you need the index mapping for
   * manipulating the graph, you have to store it in your own copy.
   * Use removeVertices() to remove several vertices.
   */
  bool removeVertex(const std::shared_ptr<HyperGraph::Vertex>& v) override;
  //! like removeVertex() for a set of vertices, visits all edges only once
  size_t removeVertices(const HyperGraph::VertexSet& vertices) override;

  /**
   * search for an edge in _activeVertices and return the iterator pointing to
   * it getActiveVertices().end() if not found
   */
  VertexContainer::const_iterator findActiveVertex(
      const OptimizableGraph::Vertex* v) const;
  /**
   * search for an edge in _activeEdges and return the iterator pointing to it
   * getActiveEdges().end() if not found
   */
  EdgeContainer::const_iterator findActiveEdge(
      const OptimizableGraph::Edge* e) const;

  //! the solver used by the optimizer
  std::shared_ptr<OptimizationAlgorithm> algorithm() const {
    return algorithm_;
  }
  std::shared_ptr<OptimizationAlgorithm> solver() { return algorithm_; }
  void setAlgorithm(const std::shared_ptr<OptimizationAlgorithm>& algorithm);

  //! push the estimate of a subset of the variables onto a stack
  virtual void push(SparseOptimizer::VertexContainer& vlist);
  //! push the estimate of a subset of the variables onto a stack
  void push(HyperGraph::VertexSet& vlist) override;
  //! push all the active vertices onto a stack
  void push() override;
  //! pop (restore) the estimate a subset of the variables from the stack
  virtual void pop(SparseOptimizer::VertexContainer& vlist);
  //! pop (restore) the estimate a subset of the variables from the stack
  void pop(HyperGraph::VertexSet& vlist) override;
  //! pop (restore) the estimate of the active vertices from the stack
  void pop() override;

  //! ignore the latest stored element on the stack, remove it from the stack
  //! but do not restore the estimate
  virtual void discardTop(SparseOptimizer::VertexContainer& vlist);
  //! same as above, but for the active vertices
  void discardTop() override;
  using OptimizableGraph::discardTop;

  /**
   * clears the graph, and polishes some intermediate structures
   * Note that this only removes nodes / edges. Parameters can be removed
   * with clearParameters().
   */
  void clear() override;

  /**
   * computes the error vectors of all edges in the activeSet, and caches them
   */
  void computeActiveErrors();

  /**
   * Like computeActiveErrors(), but within optimize() nothing is done if the
   * cached errors belong to the current estimates already. Meant for actions
   * running during the optimization. Estimates, measurements or the like which
   * an action changes are noticed after the action returns, call
   * computeActiveErrors() if the same action needs the errors.
   */
  void computeActiveErrorsIfOutdated();

  /**
   * State whether the cached errors of all active edges belong to the current
   * estimates. Set by computeActiveErrors() and Solver::buildSystem(), cleared
   * by update() and pop(). An OptimizationAlgorithm which changes estimates
   * otherwise and returns true in tracksActiveErrors() has to clear it.
   */
  void setActiveErrorsUpToDate(bool upToDate) {
    activeErrorsUpToDate_ = upToDate;
  }

  /**
   * Actions may change the estimates or the graph, the errors are outdated
   * afterwards unless the action is a SparseOptimizerTerminateAction.
   */
  void postIteration(int iter) override;

  /**
   * Run the actions registered by addComputeErrorAction(). They have to run
   * before errors are evaluated, i.e., computeActiveErrors() and
   * Solver::buildSystem() call this.
   */
  void performComputeErrorActions();

  /**
   * Linearizes the system by computing the Jacobians for the nodes
   * and edges in the graph
   */
  G2O_ATTRIBUTE_DEPRECATED(void linearizeSystem()) {
    // nothing needed, linearization is now done inside the solver
  }

  /**
   * update the estimate of the active vertices
   * @param update: the double vector containing the stacked
   * elements of the increments on the vertices.
   */
  void update(double* update);

  /**
     returns the set of batch statistics about the optimisation
  */
  const BatchStatisticsContainer& batchStatistics() const {
    return batchStatistics_;
  }
  /**
     returns the set of batch statistics about the optimisation
  */
  BatchStatisticsContainer& batchStatistics() { return batchStatistics_; }

  void setComputeBatchStatistics(bool computeBatchStatistics);

  bool computeBatchStatistics() const { return computeBatchStatistics_; }

  /**** callbacks ****/
  //! add an action to be executed before the error vectors are computed
  bool addComputeErrorAction(const std::shared_ptr<HyperGraphAction>& action);
  //! remove an action that should no longer be executed before computing the
  //! error vectors
  bool removeComputeErrorAction(
      const std::shared_ptr<HyperGraphAction>& action);

 protected:
  std::atomic<bool>* forceStopFlag_{nullptr};
  std::atomic<bool> internalStopFlag_{false};
  bool verbose_{false};

  VertexContainerRaw ivMap_;
  VertexContainer activeVertices_;  ///< sorted according to VertexIDCompare
  EdgeContainer activeEdges_;       ///< sorted according to EdgeIDCompare

  void sortVectorContainers();

  std::shared_ptr<OptimizationAlgorithm> algorithm_;

  /**
   * builds the mapping of the active vertices to the (block) row / column in
   * the Hessian
   */
  bool buildIndexMapping(SparseOptimizer::VertexContainer& vlist);
  void clearIndexMapping();

  BatchStatisticsContainer
      batchStatistics_;  ///< global statistics of the optimizer, e.g., timing,
                         ///< num-non-zeros
  bool computeBatchStatistics_{false};

 private:
  bool activeErrorsUpToDate_{false};
  bool optimizing_{false};  //!< within optimize()
};
}  // namespace g2o

#endif
