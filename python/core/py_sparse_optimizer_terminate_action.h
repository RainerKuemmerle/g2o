#pragma once

#include "g2opy.h"

#include "g2o/core/sparse_optimizer.h"
#include "g2o/core/sparse_optimizer_terminate_action.h"

namespace g2o {

inline void delcareSparseOptimizerTerminateAction(py::module_& m) {
  py::class_<SparseOptimizerTerminateAction, HyperGraphAction>(
      m, "SparseOptimizerTerminateAction")
      .def(py::init<>())
      // the C++ operator only asserts the types, so require them here
      .def(
          "__call__",
          [](SparseOptimizerTerminateAction& action,
             const SparseOptimizer& graph,
             HyperGraphAction::ParametersIteration& parameters) {
            return action(graph, parameters);
          },
          "graph"_a, "parameters"_a)
      .def("gain_threshold", &SparseOptimizerTerminateAction::gainThreshold)
      .def("set_gain_threshold",
           &SparseOptimizerTerminateAction::setGainThreshold)
      .def("max_iterations", &SparseOptimizerTerminateAction::maxIterations)
      .def("set_max_iterations",
           &SparseOptimizerTerminateAction::setMaxIterations);
}

}  // namespace g2o
