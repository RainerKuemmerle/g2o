#pragma once

#include "g2opy.h"

#include "g2o/core/hyper_graph_action.h"

namespace g2o {

inline void delcareHyperGraphAction(py::module_& m) {
  py::class_<HyperGraphAction> cls(m, "HyperGraphAction");
  py::class_<HyperGraphAction::Parameters>(cls, "Parameters").def(py::init<>());
  py::class_<HyperGraphAction::ParametersIteration,
             HyperGraphAction::Parameters>(cls, "ParametersIteration")
      .def(py::init<int>(), "iteration"_a)
      .def_rw("iteration", &HyperGraphAction::ParametersIteration::iteration);

  // class G2O_CORE_API HyperGraphElementAction{
  // class G2O_CORE_API HyperGraphElementActionCollection: public
  // HyperGraphElementAction{ class G2O_CORE_API HyperGraphActionLibrary{ class
  // G2O_CORE_API DrawAction : public HyperGraphElementAction{ class
  // RegisterActionProxy void G2O_CORE_API applyAction
}

}  // namespace g2o
