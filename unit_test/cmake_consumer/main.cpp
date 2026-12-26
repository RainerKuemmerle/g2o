// Minimal optimization problem using only the installed headers and libraries.
#include <cmath>
#include <cstdlib>
#include <iostream>
#include <memory>
#include <utility>

#include "g2o/core/block_solver.h"
#include "g2o/core/optimization_algorithm_gauss_newton.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/solvers/eigen/linear_solver_eigen.h"
#include "g2o/types/slam2d/edge_se2.h"
#include "g2o/types/slam2d/vertex_se2.h"

int main() {
  using BlockSolver = g2o::BlockSolverX;
  using LinearSolver = g2o::LinearSolverEigen<BlockSolver::PoseMatrixType>;

  g2o::SparseOptimizer optimizer;
  optimizer.setAlgorithm(
      std::make_shared<g2o::OptimizationAlgorithmGaussNewton>(
          std::make_unique<BlockSolver>(std::make_unique<LinearSolver>())));

  auto v0 = std::make_shared<g2o::VertexSE2>();
  v0->setId(0);
  v0->setFixed(true);
  auto v1 = std::make_shared<g2o::VertexSE2>();
  v1->setId(1);
  if (!optimizer.addVertex(v0) || !optimizer.addVertex(v1)) return EXIT_FAILURE;

  auto edge = std::make_shared<g2o::EdgeSE2>();
  edge->setVertex(0, v0);
  edge->setVertex(1, v1);
  edge->setMeasurement(g2o::SE2(1., 2., 0.5));
  edge->setInformation(g2o::EdgeSE2::InformationType::Identity());
  if (!optimizer.addEdge(edge)) return EXIT_FAILURE;

  if (!optimizer.initializeOptimization()) return EXIT_FAILURE;
  optimizer.optimize(10);

  const g2o::Vector3 estimate = v1->estimate().toVector();
  const double error = (estimate - g2o::Vector3(1., 2., 0.5)).norm();
  std::cout << "Error after optimization " << error << '\n';
  return error < 1e-6 ? EXIT_SUCCESS : EXIT_FAILURE;
}
