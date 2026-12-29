#include "py_optimization_algorithm.h"

#include "py_block_solver.h"

#include "g2o/core/optimization_algorithm.h"
#include "g2o/core/optimization_algorithm_dogleg.h"
#include "g2o/core/optimization_algorithm_factory.h"
#include "g2o/core/optimization_algorithm_gauss_newton.h"
#include "g2o/core/optimization_algorithm_levenberg.h"
#include "g2o/core/optimization_algorithm_property.h"
#include "g2o/core/optimization_algorithm_with_hessian.h"

namespace g2o {

void declareOptimizationAlgorithm(py::module_& m) {
  py::class_<OptimizationAlgorithm>(m, "OptimizationAlgorithm");  // NOLINT

  py::class_<OptimizationAlgorithmProperty>(  // NOLINT
      m, "OptimizationAlgorithmProperty");

  py::class_<OptimizationAlgorithmWithHessian, OptimizationAlgorithm>(
      m, "OptimizationAlgorithmWithHessian");

  py::class_<OptimizationAlgorithmGaussNewton,
             OptimizationAlgorithmWithHessian>(
      m, "OptimizationAlgorithmGaussNewton")
      .def(py::new_([](PyBlockSolverBase& blockSolver) {
        auto solver = blockSolver.solver();
        return new OptimizationAlgorithmGaussNewton(std::move(solver));
      }));

  py::enum_<Damping>(m, "Damping", "enum.Enum")
      .value("IDENTITY", Damping::kIdentity)
      .value("DIAGONAL", Damping::kDiagonal);

  py::class_<OptimizationAlgorithmLevenberg, OptimizationAlgorithmWithHessian>(
      m, "OptimizationAlgorithmLevenberg")
      .def(py::new_([](PyBlockSolverBase& blockSolver) {
        auto solver = blockSolver.solver();
        return new OptimizationAlgorithmLevenberg(std::move(solver));
      }))
      .def("set_damping", &OptimizationAlgorithmLevenberg::setDamping)
      .def("damping", &OptimizationAlgorithmLevenberg::damping)
      .def("set_max_trials_after_failure",
           &OptimizationAlgorithmLevenberg::setMaxTrialsAfterFailure,
           "max_trials"_a)
      .def("max_trials_after_failure",
           &OptimizationAlgorithmLevenberg::maxTrialsAfterFailure)
      .def("set_user_lambda_init",
           &OptimizationAlgorithmLevenberg::setUserLambdaInit, "lambda_init"_a)
      .def("user_lambda_init", &OptimizationAlgorithmLevenberg::userLambdaInit)
      .def("current_lambda", &OptimizationAlgorithmLevenberg::currentLambda)
      .def("levenberg_iteration",
           &OptimizationAlgorithmLevenberg::levenbergIteration);

  py::class_<OptimizationAlgorithmDogleg, OptimizationAlgorithmWithHessian>
      dogleg(m, "OptimizationAlgorithmDogleg");

  py::enum_<OptimizationAlgorithmDogleg::Step>(dogleg, "Step", "enum.Enum")
      .value("UNDEFINED", OptimizationAlgorithmDogleg::Step::kStepUndefined)
      .value("SD", OptimizationAlgorithmDogleg::Step::kStepSd)
      .value("GN", OptimizationAlgorithmDogleg::Step::kStepGn)
      .value("DL", OptimizationAlgorithmDogleg::Step::kStepDl);

  dogleg.def("last_step", &OptimizationAlgorithmDogleg::lastStep)
      .def("trust_region", &OptimizationAlgorithmDogleg::trustRegion)
      .def(py::new_([](PyBlockSolverBase& blockSolver) {
        auto solver = blockSolver.solver();
        return new OptimizationAlgorithmDogleg(std::move(solver));
      }));

  py::class_<AbstractOptimizationAlgorithmCreator>(  // NOLINT
      m, "AbstractOptimizationAlgorithmCreator");

  py::class_<RegisterOptimizationAlgorithmProxy>(
      m, "RegisterOptimizationAlgorithmProxy");
}

}  // end namespace g2o
