#include "py_robust_kernel.h"

#include "g2o/core/robust_kernel.h"
#include "g2o/core/robust_kernel_impl.h"

namespace g2o {
namespace {

template <typename Kernel>
void declareKernel(py::module_& m, const char* name) {
  py::class_<Kernel, RobustKernel>(m, name)
      .def(py::init<>())
      // py::new_ must not be mixed with __init__, it would hide the latter
      .def(
          "__init__",
          [](Kernel* self, double delta) {
            (new (self) Kernel())->setDelta(delta);
          },
          "delta"_a)
      .def("robustify", &Kernel::robustify, "e2"_a,
           "rho"_a)  // (double, Vector3&) -> void
      ;
}

}  // namespace

void declareRobustKernel(py::module_& m) {
  py::class_<RobustKernel>(m, "BaseRobustKernel")
      .def("robustify", &RobustKernel::robustify, "squared_error"_a,
           "rho"_a)  // (double, Vector3&) -> void
      .def("set_delta", &RobustKernel::setDelta,
           "delta"_a)                      // double -> void
      .def("delta", &RobustKernel::delta)  // -> double
      ;

  py::class_<RobustKernelScaleDelta, RobustKernel>(m, "RobustKernelScaleDelta")
      .def(py::init<>())
      .def(py::init<double>(), "delta"_a = 1.)
      .def(py::init<const RobustKernelPtr&, double>(), "kernel"_a,
           "delta"_a = 1., py::keep_alive<1, 2>())
      .def("kernel", &RobustKernelScaleDelta::kernel,
           py::sig("def kernel(self) -> BaseRobustKernel | None"))
      .def("set_kernel", &RobustKernelScaleDelta::setKernel, "ptr"_a,
           py::keep_alive<1, 2>())  // const RobustKernelPtr& ->
      .def("robustify", &RobustKernelScaleDelta::robustify, "error"_a,
           "rho"_a)  // (double, Vector3&) -> void
      ;

  declareKernel<RobustKernelHuber>(m, "RobustKernelHuber");
  declareKernel<RobustKernelPseudoHuber>(m, "RobustKernelPseudoHuber");
  declareKernel<RobustKernelCauchy>(m, "RobustKernelCauchy");
  declareKernel<RobustKernelGemanMcClure>(m, "RobustKernelGemanMcClure");
  declareKernel<RobustKernelWelsch>(m, "RobustKernelWelsch");
  declareKernel<RobustKernelFair>(m, "RobustKernelFair");
  declareKernel<RobustKernelTukey>(m, "RobustKernelTukey");
  declareKernel<RobustKernelSaturated>(m, "RobustKernelSaturated");
  declareKernel<RobustKernelDCS>(m, "RobustKernelDCS");
}

}  // end namespace g2o
