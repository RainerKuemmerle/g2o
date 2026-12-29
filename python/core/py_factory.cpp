#include "py_factory.h"

#include <optional>

#include "g2o/core/factory.h"
#include "g2o/core/hyper_graph.h"
#include "g2o/core/optimizable_graph.h"
#include "g2o/core/parameter.h"

namespace g2o {
namespace {

//! the element as the most derived type known to Python, None for unknown tags
py::object construct(const Factory& factory, const std::string& tag) {
  const std::shared_ptr<HyperGraph::HyperGraphElement> element =
      factory.construct(tag);
  if (!element) return py::none();
  // cast to a bound base class, in case the type itself is not bound
  if (auto v = std::dynamic_pointer_cast<OptimizableGraph::Vertex>(element))
    return py::cast(v);
  if (auto e = std::dynamic_pointer_cast<OptimizableGraph::Edge>(element))
    return py::cast(e);
  if (auto p = std::dynamic_pointer_cast<Parameter>(element))
    return py::cast(p);
  if (auto d = std::dynamic_pointer_cast<HyperGraph::Data>(element))
    return py::cast(d);
  const std::string msg = "type of " + tag + " is not available in Python";
  throw py::type_error(msg.c_str());
}

}  // namespace

void declareFactory(py::module_& m) {
  // Wrap Factory::TypeInfo struct
  py::class_<Factory::TypeInfo>(m, "FactoryTypeInfo")
      .def(py::init<>())
      .def_rw("element_type_bit", &Factory::TypeInfo::elementTypeBit)
      .def_rw("dimension", &Factory::TypeInfo::dimension)
      .def_rw("dimension_at_compile_time",
              &Factory::TypeInfo::dimension_at_compile_time)
      .def_rw("minimal_dimension", &Factory::TypeInfo::minimal_dimension)
      .def_rw("number_vertices", &Factory::TypeInfo::number_vertices)
      .def_rw("number_vertices_at_compile_time",
              &Factory::TypeInfo::number_vertices_at_compile_time)
      .def_rw("number_parameters", &Factory::TypeInfo::number_parameters)
      .def_rw("error_dimension", &Factory::TypeInfo::error_dimension)
      .def_rw("error_dimension_at_compile_time",
              &Factory::TypeInfo::error_dimension_at_compile_time);

  py::class_<Factory>(m, "Factory", py::never_destruct{})
      .def_static(
          "instance", []() -> Factory* { return &Factory::instance(); },
          py::rv_policy::reference)
      .def(
          "knows_tag",
          [](Factory& factory, const std::string& tag) {
            int elementType = -1;
            std::optional<HyperGraph::HyperGraphElementType> type;
            const bool result = factory.knowsTag(tag, &elementType);
            if (result)
              type =
                  static_cast<HyperGraph::HyperGraphElementType>(elementType);
            return std::make_pair(result, type);
          },
          "tag"_a)
      .def("known_types",
           [](Factory& factory) {
             std::vector<std::string> types;
             factory.fillKnownTypes(types);
             return types;
           })
      .def("construct", &construct, "tag"_a,
           py::sig("def construct(self, tag: str) -> "
                   "g2opy.OptimizableGraph.OptimizableGraph_Vertex | "
                   "g2opy.OptimizableGraph.OptimizableGraph_Edge | Parameter | "
                   "g2opy.HyperGraph.Data | None"))
      .def(
          "type_info",
          [](Factory& factory, const std::string& tag) {
            return factory.typeInfo(tag);
          },
          "tag"_a);
}

}  // end namespace g2o
