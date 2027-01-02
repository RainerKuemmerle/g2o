#pragma once

#include "g2opy.h"

#include "g2o/core/optimizable_graph.h"

namespace g2o::detail {

//! raise instead of crashing on an edge which is not set up
inline void checkComplete(const OptimizableGraph::Edge& edge) {
  for (const auto& v : edge.vertices())
    if (!v) throw py::value_error("vertex of the edge is not set");
  if (edge.dimension() <= 0)
    throw py::value_error("dimension of the edge is not set");
}

//! compute_jacobians() which raises instead of silently doing nothing
inline void computeJacobians(OptimizableGraph::Edge& edge) {
  checkComplete(edge);
  const py::gil_scoped_release release;  // waits for locks of the vertices
  edge.computeJacobians();
}

}  // namespace g2o::detail
