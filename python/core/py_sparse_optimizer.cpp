#include "py_sparse_optimizer.h"

#include <atomic>
#include <memory>
#include <sstream>
#include <string>
#include <utility>

#include "g2o/core/estimate_propagator.h"
#include "g2o/core/hyper_graph_action.h"
#include "g2o/core/optimization_algorithm.h"
#include "g2o/core/optimization_algorithm_dogleg.h"
#include "g2o/core/optimization_algorithm_factory.h"
#include "g2o/core/optimization_algorithm_gauss_newton.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/core/optimization_algorithm_with_hessian.h"
#include "g2o/core/sparse_optimizer.h"

namespace g2o {

void declareSparseOptimizer(py::module_& m) {
  using CLS = SparseOptimizer;

  py::class_<CLS, OptimizableGraph>(m, "SparseOptimizer")
      // ATTENTION: _solver & _statistics is own by SparseOptimizer and will be
      // deleted in its destructor.
      .def(py::init<>())

      .def("initialize_optimization",
           static_cast<bool (CLS::*)(HyperGraph::EdgeSet&)>(
               &CLS::initializeOptimization),
           "eset"_a,
           py::call_guard<py::gil_scoped_release>())  // virtual
      .def("initialize_optimization",
           static_cast<bool (CLS::*)(HyperGraph::VertexSet&, int)>(
               &CLS::initializeOptimization),
           "vset"_a, "level"_a = 0,
           py::call_guard<py::gil_scoped_release>())  // virtual
      .def("initialize_optimization",
           static_cast<bool (CLS::*)(int)>(&CLS::initializeOptimization),
           "level"_a = 0,
           py::call_guard<py::gil_scoped_release>())  // virtual

      .def("update_initialization", &CLS::updateInitialization, "vset"_a,
           "eset"_a)  // virtual, ->bool
      .def("compute_initial_guess",
           static_cast<void (CLS::*)()>(&CLS::computeInitialGuess))  // virtual
      .def("compute_initial_guess",
           static_cast<void (CLS::*)(EstimatePropagatorCostBase&)>(
               &CLS::computeInitialGuess),
           "propagator"_a)  // virtual

      .def("optimize", &CLS::optimize, "iterations"_a, "online"_a = false,
           py::call_guard<py::gil_scoped_release>())  // -> int
      .def(
          "compute_marginals",
          [](CLS& optimizer,
             const std::vector<std::pair<int, int>>& block_indices) {
            auto* spinv = new SparseBlockMatrix<MatrixX>();
            bool result = optimizer.computeMarginals(*spinv, block_indices);
            return std::make_pair(spinv, result);
          },
          py::call_guard<py::gil_scoped_release>())
      .def(
          "compute_marginals",
          [](CLS& optimizer, const OptimizableGraph::Vertex* vertex) {
            auto* spinv = new SparseBlockMatrix<MatrixX>();
            bool result = optimizer.computeMarginals(*spinv, vertex);
            return std::make_pair(spinv, result);
          },
          py::call_guard<py::gil_scoped_release>())
      .def(
          "compute_marginals",
          [](CLS& optimizer,
             const OptimizableGraph::VertexContainer& vertices) {
            auto* spinv = new SparseBlockMatrix<MatrixX>();
            bool result = optimizer.computeMarginals(*spinv, vertices);
            return std::make_pair(spinv, result);
          },
          py::call_guard<py::gil_scoped_release>())

      // The gauge should be fixed() and then the optimization can work (if no
      // additional dof are in the system. The default implementation returns a
      // node with maximum dimension.
      .def("find_gauge", &CLS::findGauge,
           py::sig("def find_gauge(self) -> "
                   "g2opy.OptimizableGraph.OptimizableGraph_Vertex | None"))
      .def("gauge_freedom", &CLS::gaugeFreedom)           // -> bool
      .def("active_chi2", &CLS::activeChi2)               // -> double
      .def("active_robust_chi2", &CLS::activeRobustChi2)  // -> double
      .def("num_connected_components", &CLS::numConnectedComponents,
           "level"_a = 0)
      .def("is_connected", &CLS::isConnected, "level"_a = 0)
      .def("print_graph_summary",
           [](CLS& optimizer) {
             std::ostringstream os;
             optimizer.printGraphSummary(os);
             return os.str();
           })
      .def("verbose", &CLS::verbose)  // -> bool
      .def("set_verbose", &CLS::setVerbose,
           "verbose"_a)  // -> void

      .def(
          "set_force_stop_flag",
          [](py::handle_t<CLS> self, bool flag) {
            auto& optimizer = py::cast<CLS&>(self);
            if (optimizer.forceStopFlag()) {
              optimizer.forceStopFlag()->store(flag);
              return;
            }
            // the optimizer only stores a pointer, tie the flag to the lifetime
            // of the python object
            auto stop_flag = std::make_unique<std::atomic<bool>>(flag);
            optimizer.setForceStopFlag(stop_flag.get());
            py::detail::keep_alive(self.ptr(), stop_flag.release(),
                                   [](void* p) noexcept {
                                     delete static_cast<std::atomic<bool>*>(p);
                                   });
          },
          "flag"_a)
      .def("force_stop_flag", &CLS::terminate)  // -> bool
      .def("terminate", &CLS::terminate)        // -> bool

      .def("index_mapping", &CLS::indexMapping)  // -> const VertexContainer&
      .def("active_vertices",
           &CLS::activeVertices)               // -> const VertexContainer&
      .def("active_edges", &CLS::activeEdges)  // -> const EdgeContainer&
      .def("remove_vertex", &CLS::removeVertex, "v"_a)  // virtual, -> bool

      .def(
          "find_active_vertex",
          [](const CLS& optimizer, const OptimizableGraph::Vertex* v)
              -> std::shared_ptr<OptimizableGraph::Vertex> {
            const auto it = optimizer.findActiveVertex(v);
            if (it == optimizer.activeVertices().end()) return nullptr;
            return *it;
          },
          "v"_a,
          py::sig("def find_active_vertex(self, v: "
                  "g2opy.OptimizableGraph.OptimizableGraph_Vertex) "
                  "-> g2opy.OptimizableGraph.OptimizableGraph_Vertex | None"))
      .def(
          "find_active_edge",
          [](const CLS& optimizer, const OptimizableGraph::Edge* e)
              -> std::shared_ptr<OptimizableGraph::Edge> {
            const auto it = optimizer.findActiveEdge(e);
            if (it == optimizer.activeEdges().end()) return nullptr;
            return *it;
          },
          "e"_a,
          py::sig("def find_active_edge(self, e: "
                  "g2opy.OptimizableGraph.OptimizableGraph_Edge) "
                  "-> g2opy.OptimizableGraph.OptimizableGraph_Edge | None"))
      .def("algorithm", &CLS::algorithm,
           py::sig("def algorithm(self) -> OptimizationAlgorithm | None"))
      .def("solver", &CLS::solver,
           py::sig("def solver(self) -> OptimizationAlgorithm | None"))
      //.def("set_algorithm", &CLS::setAlgorithm,
      //        "algorithm"_a, py::keep_alive<1, 2>()) // -> void

      .def(
          "set_algorithm",
          [](CLS& optimizer,
             const std::shared_ptr<OptimizationAlgorithm>& algorithm) {
            optimizer.setAlgorithm(algorithm);
          },
          py::keep_alive<1, 2>())
      .def(
          "set_algorithm",
          [](CLS& optimizer,
             const std::shared_ptr<OptimizationAlgorithmWithHessian>&
                 algorithm) { optimizer.setAlgorithm(algorithm); },
          py::keep_alive<1, 2>())
      .def(
          "set_algorithm",
          [](CLS& optimizer,
             const std::shared_ptr<OptimizationAlgorithmGaussNewton>&
                 algorithm) { optimizer.setAlgorithm(algorithm); },
          py::keep_alive<1, 2>())
      .def(
          "set_algorithm",
          [](CLS& optimizer,
             const std::shared_ptr<OptimizationAlgorithmLevenberg>& algorithm) {
            optimizer.setAlgorithm(algorithm);
          },
          py::keep_alive<1, 2>())
      .def(
          "set_algorithm",
          [](CLS& optimizer,
             const std::shared_ptr<OptimizationAlgorithmDogleg>& algorithm) {
            optimizer.setAlgorithm(algorithm);
          },
          py::keep_alive<1, 2>())

      .def("push",
           static_cast<void (CLS::*)(SparseOptimizer::VertexContainer&)>(
               &CLS::push),
           "vlist"_a)
      .def("push",
           static_cast<void (CLS::*)(HyperGraph::VertexSet&)>(&CLS::push),
           "vlist"_a)
      .def("push", static_cast<void (CLS::*)()>(&CLS::push))

      .def("pop",
           static_cast<void (CLS::*)(SparseOptimizer::VertexContainer&)>(
               &CLS::pop),
           "vlist"_a)
      .def("pop", static_cast<void (CLS::*)(HyperGraph::VertexSet&)>(&CLS::pop),
           "vlist"_a)
      .def("pop", static_cast<void (CLS::*)()>(&CLS::pop))

      .def("discard_top",
           static_cast<void (CLS::*)(SparseOptimizer::VertexContainer&)>(
               &CLS::discardTop))  // -> void
      .def("discard_top", static_cast<void (CLS::*)()>(&CLS::discardTop))

      .def("clear", &CLS::clear)  // virtual, -> void
      .def("compute_active_errors", &CLS::computeActiveErrors,
           py::call_guard<py::gil_scoped_release>())  // virtual, -> void
      .def(
          "update",
          [](CLS& optimizer, const VectorX& update) {
            Eigen::Index size = 0;
            for (const auto* v : optimizer.indexMapping())
              size += v->dimension();
            if (update.size() != size) {
              const std::string msg = "update has size " +
                                      std::to_string(update.size()) +
                                      ", expected " + std::to_string(size);
              throw py::value_error(msg.c_str());
            }
            VectorX buffer = update;  // CLS::update takes a non-const pointer
            optimizer.update(buffer.data());
          },
          "update"_a)

      .def("batch_statistics",
           static_cast<const BatchStatisticsContainer& (CLS::*)() const>(
               &CLS::batchStatistics))
      .def("set_compute_batch_statistics",
           &CLS::setComputeBatchStatistics)  // -> void
      .def("compute_batch_statistics", &CLS::computeBatchStatistics)

      // callbacks
      .def("add_compute_error_action", &CLS::addComputeErrorAction,
           "action"_a)  // -> bool
      .def("remove_compute_error_action", &CLS::removeComputeErrorAction,
           "action"_a)  // -> bool

      ;
}

}  // end namespace g2o
