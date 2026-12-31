#pragma once

#include <atomic>
#include <optional>
#include <string>
#include <type_traits>

#include "g2opy.h"

//! state of an edge which may be implemented in Python
struct PyEdgeState {
  enum class Implementation : signed char { kUnknown, kCpp, kPython };
  //! whether the Python class implements evaluate(), found on the first call
  std::atomic<Implementation> implementation{Implementation::kUnknown};
};

namespace g2o::detail {

//! true if the class or the instance has a method written in Python
inline bool isDefinedInPython(py::handle self, const char* name) {
  if (!py::hasattr(self, name)) return false;
  const py::object attr = self.attr(name);
  return PyMethod_Check(attr.ptr()) || PyFunction_Check(attr.ptr());
}

//! requires the GIL
inline PyEdgeState::Implementation findImplementation(py::handle self) {
  // the interface before evaluate(), do not silently ignore it
  for (const char* name : {"compute_error", "linearize_oplus"}) {
    if (!isDefinedInPython(self, name)) continue;
    const std::string message =
        std::string(name) +
        "() of an edge is no longer called, implement "
        "evaluate(self, with_jacobians) -> bool instead";
    throw py::type_error(message.c_str());
  }
  return isDefinedInPython(self, "evaluate")
             ? PyEdgeState::Implementation::kPython
             : PyEdgeState::Implementation::kCpp;
}

/**
 * Call evaluate() of the Python class.
 * @return the result or nothing, if the Python class does not implement it
 */
inline std::optional<bool> evaluateInPython(PyEdgeState& state, py::handle self,
                                            bool withJacobians) {
  using Implementation = PyEdgeState::Implementation;
  Implementation implementation = state.implementation;
  if (implementation == Implementation::kCpp) return std::nullopt;

  py::gil_scoped_acquire gil;
  if (implementation == Implementation::kUnknown) {
    implementation = findImplementation(self);
    state.implementation = implementation;
    if (implementation == Implementation::kCpp) return std::nullopt;
  }
  const py::object result = self.attr("evaluate")(withJacobians);
  if (!withJacobians) return true;  // the value is ignored
  if (!PyBool_Check(result.ptr()))
    throw py::type_error(
        "evaluate(with_jacobians=True) has to return a bool: True if it wrote "
        "the Jacobians, False to compute them numerically");
  return result.ptr() == Py_True;
}

}  // namespace g2o::detail

template <class EdgeBase>
class PyEdgeTrampoline : public EdgeBase, public PyEdgeState {
 public:
  NB_TRAMPOLINE(EdgeBase, 1);
  // Not using NB_OVERRIDE: it calls the C++ function if the Python one of the
  // same edge is running, e.g., for compute_error() within evaluate().
  bool evaluate(bool withJacobians) override {
    const std::optional<bool> result = g2o::detail::evaluateInPython(
        *this, nb_trampoline.base(), withJacobians);
    if (result) return *result;
    if constexpr (std::is_abstract_v<EdgeBase>)
      throw py::type_error(
          "implement evaluate(self, with_jacobians) -> bool for this edge");
    else
      return EdgeBase::evaluate(withJacobians);
  }
};
