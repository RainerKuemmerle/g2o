#include "py_block_solver.h"

#include <memory>

#include "g2o/config.h"
#include "g2o/core/solver.h"

namespace g2o {
namespace {

template <typename LinearSolverT, typename BlockSolverT>
class PyLinearSolver {
 public:
  // std::unique_ptr<typename BlockSolverT::LinearSolverType> solver;
  std::unique_ptr<LinearSolverT> solver;

  PyLinearSolver() : solver(std::make_unique<LinearSolverT>()) {};

  //! the solver, throws if a block solver already took ownership of it
  LinearSolverT& get() {
    if (!solver)
      throw py::value_error(
          "linear solver was already passed to a block solver");
    return *solver;
  }

  std::unique_ptr<LinearSolverT> release() {
    get();
    return std::move(solver);
  }
};

template <typename LinearSolverT, typename BlockSolverT>
auto templatedPyLinearSolverWithoutOptions(py::module_& m,
                                           const std::string& suffix) {
  using CLS = PyLinearSolver<LinearSolverT, BlockSolverT>;

  py::class_<CLS> cls(m, ("LinearSolver" + suffix).c_str());
  cls.def(py::init<>());
  return cls;
}

template <typename LinearSolverT, typename BlockSolverT>
auto templatedPyLinearSolverWithoutOrdering(py::module_& m,
                                            const std::string& suffix) {
  using CLS = PyLinearSolver<LinearSolverT, BlockSolverT>;

  auto cls = templatedPyLinearSolverWithoutOptions<LinearSolverT, BlockSolverT>(
      m, suffix);
  cls.def("set_write_debug",
          [](CLS& ls, bool debug) { ls.get().setWriteDebug(debug); })
      .def("write_debug", [](CLS& ls) { return ls.get().writeDebug(); });
  return cls;
}

template <typename LinearSolverT, typename BlockSolverT>
void templatedPyLinearSolver(py::module_& m, const std::string& suffix) {
  using CLS = PyLinearSolver<LinearSolverT, BlockSolverT>;

  templatedPyLinearSolverWithoutOrdering<LinearSolverT, BlockSolverT>(m, suffix)
      .def("set_block_ordering", [](CLS& ls, bool blockOrdering) {
        ls.get().setBlockOrdering(blockOrdering);
      });
}

template <typename BlockSolverT>
class PyBlockSolver : public PyBlockSolverBase {
 public:
  std::unique_ptr<BlockSolverT> block_solver;

  using PoseMatrixType = typename BlockSolverT::PoseMatrixType;

  template <typename LinearSolverT>
  explicit PyBlockSolver(
      PyLinearSolver<LinearSolverT, BlockSolverT>& linearSolver)
      : block_solver(std::make_unique<BlockSolverT>(linearSolver.release())) {};

  //! the solver, throws if an algorithm already took ownership of it
  BlockSolverT& get() {
    if (!block_solver)
      throw py::value_error(
          "block solver was already passed to an optimization algorithm");
    return *block_solver;
  }

  std::unique_ptr<Solver> solver() override {
    get();
    return std::move(block_solver);
  };
};

template <typename BlockSolverT>
void templatedPyBlockSolver(py::module_& m, const std::string& suffix) {
  using CLS = PyBlockSolver<BlockSolverT>;
  using PoseMatrixType = typename CLS::PoseMatrixType;

  py::class_<CLS, PyBlockSolverBase> cls(m, ("BlockSolver" + suffix).c_str());
  cls
#if G2O_HAVE_CHOLMOD
      .def(py::init<PyLinearSolver<g2o::LinearSolverCholmod<PoseMatrixType>,
                                   BlockSolverT>&>())
#endif
#if G2O_HAVE_CSPARSE
      .def(py::init<PyLinearSolver<g2o::LinearSolverCSparse<PoseMatrixType>,
                                   BlockSolverT>&>())
#endif
      .def(py::init<PyLinearSolver<g2o::LinearSolverEigen<PoseMatrixType>,
                                   BlockSolverT>&>())
      .def(py::init<PyLinearSolver<g2o::LinearSolverDense<PoseMatrixType>,
                                   BlockSolverT>&>())
      .def(py::init<PyLinearSolver<g2o::LinearSolverPCG<PoseMatrixType>,
                                   BlockSolverT>&>())
      .def("set_write_debug",
           [](CLS& ls, bool debug) { ls.get().setWriteDebug(debug); })
      .def("write_debug", [](CLS& ls) { return ls.get().writeDebug(); });

  // only available for blocks of fixed size
  if constexpr (PoseMatrixType::RowsAtCompileTime != Eigen::Dynamic) {
    cls.def(
        py::init<PyLinearSolver<g2o::LinearSolverBlockCholesky<PoseMatrixType>,
                                BlockSolverT>&>());
  }
}

}  // namespace

void declareBlockSolver(py::module_& m) {
  py::class_<BlockSolverBase, Solver>(m, "BlockSolverBase");  // NOLINT

  py::class_<PyBlockSolverBase>(m, "PyBlockSolverBase");  // NOLINT

  using MatrixSE2 = BlockSolver_3_2::PoseMatrixType;
  using MatrixSE3 = BlockSolver_6_3::PoseMatrixType;
  using MatrixSim3 = BlockSolver_7_3::PoseMatrixType;
  using MatrixX = BlockSolverX::PoseMatrixType;

#if G2O_HAVE_CHOLMOD
  templatedPyLinearSolver<g2o::LinearSolverCholmod<MatrixSE2>, BlockSolver_3_2>(
      m, "CholmodSE2");
  templatedPyLinearSolver<g2o::LinearSolverCholmod<MatrixSE3>, BlockSolver_6_3>(
      m, "CholmodSE3");
  templatedPyLinearSolver<g2o::LinearSolverCholmod<MatrixSim3>,
                          BlockSolver_7_3>(m, "CholmodSim3");
  templatedPyLinearSolver<g2o::LinearSolverCholmod<MatrixX>, BlockSolverX>(
      m, "CholmodX");
#endif

#if G2O_HAVE_CSPARSE
  templatedPyLinearSolver<g2o::LinearSolverCSparse<MatrixSE2>, BlockSolver_3_2>(
      m, "CSparseSE2");
  templatedPyLinearSolver<g2o::LinearSolverCSparse<MatrixSE3>, BlockSolver_6_3>(
      m, "CSparseSE3");
  templatedPyLinearSolver<g2o::LinearSolverCSparse<MatrixSim3>,
                          BlockSolver_7_3>(m, "CSparseSim3");
  templatedPyLinearSolver<g2o::LinearSolverCSparse<MatrixX>, BlockSolverX>(
      m, "CSparseX");
#endif

  templatedPyLinearSolver<g2o::LinearSolverEigen<MatrixSE2>, BlockSolver_3_2>(
      m, "EigenSE2");
  templatedPyLinearSolver<g2o::LinearSolverEigen<MatrixSE3>, BlockSolver_6_3>(
      m, "EigenSE3");
  templatedPyLinearSolver<g2o::LinearSolverEigen<MatrixSim3>, BlockSolver_7_3>(
      m, "EigenSim3");
  templatedPyLinearSolver<g2o::LinearSolverEigen<MatrixX>, BlockSolverX>(
      m, "EigenX");

  templatedPyLinearSolverWithoutOptions<g2o::LinearSolverDense<MatrixSE2>,
                                        BlockSolver_3_2>(m, "DenseSE2");
  templatedPyLinearSolverWithoutOptions<g2o::LinearSolverDense<MatrixSE3>,
                                        BlockSolver_6_3>(m, "DenseSE3");
  templatedPyLinearSolverWithoutOptions<g2o::LinearSolverDense<MatrixSim3>,
                                        BlockSolver_7_3>(m, "DenseSim3");
  templatedPyLinearSolverWithoutOptions<g2o::LinearSolverDense<MatrixX>,
                                        BlockSolverX>(m, "DenseX");

  templatedPyLinearSolverWithoutOptions<g2o::LinearSolverPCG<MatrixSE2>,
                                        BlockSolver_3_2>(m, "PCGSE2");
  templatedPyLinearSolverWithoutOptions<g2o::LinearSolverPCG<MatrixSE3>,
                                        BlockSolver_6_3>(m, "PCGSE3");
  templatedPyLinearSolverWithoutOptions<g2o::LinearSolverPCG<MatrixSim3>,
                                        BlockSolver_7_3>(m, "PCGSim3");
  templatedPyLinearSolverWithoutOptions<g2o::LinearSolverPCG<MatrixX>,
                                        BlockSolverX>(m, "PCGX");

  templatedPyLinearSolverWithoutOrdering<
      g2o::LinearSolverBlockCholesky<MatrixSE2>, BlockSolver_3_2>(
      m, "BlockCholeskySE2");
  templatedPyLinearSolverWithoutOrdering<
      g2o::LinearSolverBlockCholesky<MatrixSE3>, BlockSolver_6_3>(
      m, "BlockCholeskySE3");
  templatedPyLinearSolverWithoutOrdering<
      g2o::LinearSolverBlockCholesky<MatrixSim3>, BlockSolver_7_3>(
      m, "BlockCholeskySim3");

  templatedPyBlockSolver<BlockSolver_3_2>(m, "SE2");
  templatedPyBlockSolver<BlockSolver_6_3>(m, "SE3");
  templatedPyBlockSolver<BlockSolver_7_3>(m, "Sim3");
  templatedPyBlockSolver<BlockSolverX>(m, "X");
}

}  // end namespace g2o
