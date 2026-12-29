#include "py_core.h"

#include "core/py_io_format.h"
#include "py_abstract_graph.h"
#include "py_batch_stats.h"
#include "py_block_solver.h"
#include "py_eigen_types.h"
#include "py_estimate_propagator.h"
#include "py_factory.h"
#include "py_hyper_dijkstra.h"
#include "py_hyper_graph.h"
#include "py_hyper_graph_action.h"
#include "py_io_format.h"
#include "py_jacobian_workspace.h"
#include "py_optimizable_graph.h"
#include "py_optimization_algorithm.h"
#include "py_parameter.h"
#include "py_robust_kernel.h"
#include "py_solver.h"
#include "py_sparse_block_matrix.h"
#include "py_sparse_optimizer.h"
#include "py_sparse_optimizer_terminate_action.h"

namespace g2o {

void declareCore(py::module_& m) {
  declareIOFormat(m);
  declareAbstractGraph(m);
  declareHyperGraph(m);
  declareOptimizableGraph(m);
  declareSparseOptimizer(m);

  delcareHyperGraphAction(m);
  delcareHyperDijkstra(m);
  delcareEstimatePropagator(m);
  delcareSparseBlockMatrix(m);

  declareFactory(m);

  declareEigenTypes(m);
  declareParameter(m);
  declareParameterContainer(m);
  declareG2OBatchStatistics(m);

  declareJacobianWorkspace(m);
  // NOTE: Base vertex/edge classes not exposed for Python subclassing
  // due to complexity with pybind11 trampoline classes. Users can use
  // VertexVectorX and VariableVectorXEdge for dynamic optimization variables.
  // declareBaseVertex(m);
  // declareBaseEdge(m);
  // declareBaseVariableSizedEdge(m);

  declareRobustKernel(m);
  declareSolver(m);
  declareBlockSolver(m);

  declareOptimizationAlgorithm(m);
  delcareSparseOptimizerTerminateAction(m);
}

}  // namespace g2o
