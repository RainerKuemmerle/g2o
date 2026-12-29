#pragma once

#include "g2opy.h"

#include "g2o/core/optimizable_graph.h"

namespace g2o::detail {

//! compute_jacobians() which raises instead of silently doing nothing
inline void computeJacobians(OptimizableGraph::Edge& edge) {
  for (const auto& v : edge.vertices())
    if (!v) throw py::value_error("vertex of the edge is not set");
  if (edge.dimension() <= 0)
    throw py::value_error("dimension of the edge is not set");
  edge.computeJacobians();
}

}  // namespace g2o::detail
