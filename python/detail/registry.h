#pragma once

#include <sstream>
#include <stdexcept>
#include <string>
#include <tuple>
#include <unordered_set>

#include "g2opy.h"
#include "nanobind/ndarray.h"
#include "python/detail/jacobians.h"
#include "python/trampoline/py_edge_trampoline.h"

#include "g2o/core/base_binary_edge.h"
#include "g2o/core/base_fixed_sized_edge.h"
#include "g2o/core/base_unary_edge.h"
#include "g2o/core/base_variable_sized_edge.h"

namespace g2o::detail {

class Registry {
 public:
  explicit Registry(py::module_& m)
      : mod_(m),
        private_mod_(mod_.def_submodule(
            "private", "Classes private to the implementation")) {}

  template <typename EdgeType, typename Trampoline = PyEdgeTrampoline<EdgeType>>
  auto registerEdgeFixed(const char* name) {
    if constexpr (std::tuple_size_v<typename EdgeType::VertexTypeTuple> == 1) {
      this->registerUnaryEdge<EdgeType::kDimension,
                              typename EdgeType::Measurement,
                              typename EdgeType::VertexXiType>();
      return py::class_<EdgeType,
                        BaseUnaryEdge<EdgeType::kDimension,
                                      typename EdgeType::Measurement,
                                      typename EdgeType::VertexXiType>,
                        Trampoline>(mod_, name)
          .def(py::init<>())
          .def("evaluate", &evaluate<EdgeType>, "with_jacobians"_a);
    } else if constexpr (std::tuple_size_v<
                             typename EdgeType::VertexTypeTuple> == 2) {
      this->registerBinaryEdge<
          EdgeType::kDimension, typename EdgeType::Measurement,
          typename EdgeType::VertexXiType, typename EdgeType::VertexXjType>();
      return py::class_<EdgeType,
                        BaseBinaryEdge<EdgeType::kDimension,
                                       typename EdgeType::Measurement,
                                       typename EdgeType::VertexXiType,
                                       typename EdgeType::VertexXjType>,
                        Trampoline>(mod_, name)
          .def(py::init<>())
          .def("evaluate", &evaluate<EdgeType>, "with_jacobians"_a);
    } else if constexpr (std::tuple_size_v<
                             typename EdgeType::VertexTypeTuple> == 3) {
      this->registerNEdge<EdgeType::kDimension, typename EdgeType::Measurement,
                          typename EdgeType::template NthType<0>,
                          typename EdgeType::template NthType<1>,
                          typename EdgeType::template NthType<2>>();
      return py::class_<
                 EdgeType,
                 BaseFixedSizedEdge<EdgeType::kDimension,
                                    typename EdgeType::Measurement,
                                    typename EdgeType::template NthType<0>,
                                    typename EdgeType::template NthType<1>,
                                    typename EdgeType::template NthType<2>>,
                 Trampoline>(mod_, name)
          .def(py::init<>())
          .def("evaluate", &evaluate<EdgeType>, "with_jacobians"_a);
    } else {
      static_assert(
          std::tuple_size_v<typename EdgeType::VertexTypeTuple> < 0 ||
              std::tuple_size_v<typename EdgeType::VertexTypeTuple> > 3,
          "Not implemented size of fixed edge");
      return 0;
    }
  }

  template <typename EdgeType, typename Trampoline = PyEdgeTrampoline<EdgeType>>
  auto registerVariableEdge(const char* name) {
    this->registerBaseVariableEdge<EdgeType::kDimension,
                                   typename EdgeType::Measurement>();
    return py::class_<EdgeType,
                      BaseVariableSizedEdge<EdgeType::kDimension,
                                            typename EdgeType::Measurement>,
                      Trampoline>(mod_, name)
        .def(py::init<>())
        .def("evaluate", &evaluate<EdgeType>, "with_jacobians"_a);
  }

  template <typename VertexType>
  auto registerVertex(const char* name) {
    return py::class_<VertexType, OptimizableGraph::Vertex>(mod_, name)
        .def(py::init<>())
        .def("hessian",
             [](const VertexType& v) { return MatrixX(v.hessianMap()); })
        .def("b", static_cast<typename VertexType::BVector& (VertexType::*)()>(
                      &VertexType::b))
        .def("estimate", &VertexType::estimate)
        .def("set_estimate", &VertexType::setEstimate, "et"_a,
             py::keep_alive<1, 2>());
  }

  py::module_& mod() { return mod_; }

  template <int D, typename E, typename VertexXi>
  void registerUnaryEdge() {
    using CLS = BaseUnaryEdge<D, E, VertexXi>;

    const std::string dim_str = D > 0 ? std::to_string(D) : "Dyn";
    const std::string measurement_str = typeid(E).name();
    const std::string vi_str = typeid(VertexXi).name();

    std::stringstream suffix;
    suffix << dim_str << '_' << measurement_str << '_' << vi_str;
    const std::string binary_edge_name = "BaseUnaryEdge" + suffix.str();

    this->registerBaseFixedSizedEdge<D, E, VertexXi>(suffix.str());

    if (registered_edges_.count(binary_edge_name) > 0) {
      return;
    }
    registered_edges_.insert(binary_edge_name);

    py::class_<CLS, BaseFixedSizedEdge<D, E, VertexXi>> cls(
        private_mod_, binary_edge_name.c_str());
    defJacobianOplus(cls, "jacobian_oplus_xi", 0);  // -> JacobianXiOplusType&
  }

  template <int D, typename E, typename VertexXi, typename VertexXj>
  void registerBinaryEdge() {
    using CLS = BaseBinaryEdge<D, E, VertexXi, VertexXj>;

    const std::string dim_str = D > 0 ? std::to_string(D) : "Dyn";
    const std::string measurement_str = typeid(E).name();
    const std::string vi_str = typeid(VertexXi).name();
    const std::string vj_str = typeid(VertexXj).name();

    std::stringstream suffix;
    suffix << dim_str << '_' << measurement_str << '_' << vi_str << '_'
           << vj_str;
    const std::string binary_edge_name = "BaseBinaryEdge_" + suffix.str();

    this->registerBaseFixedSizedEdge<D, E, VertexXi, VertexXj>(suffix.str());

    if (registered_edges_.count(binary_edge_name) > 0) {
      return;
    }
    registered_edges_.insert(binary_edge_name);

    py::class_<CLS, BaseFixedSizedEdge<D, E, VertexXi, VertexXj>> cls(
        private_mod_, binary_edge_name.c_str());
    defJacobianOplus(cls, "jacobian_oplus_xi", 0);  // -> JacobianXiOplusType&
    defJacobianOplus(cls, "jacobian_oplus_xj", 1);  // -> JacobianXjOplusType&
  }

  template <int D, typename E, typename VertexXi, typename VertexXj,
            typename VertexXk>
  void registerNEdge() {
    const std::string dim_str = D > 0 ? std::to_string(D) : "Dyn";
    const std::string measurement_str = typeid(E).name();
    const std::string vi_str = typeid(VertexXi).name();
    const std::string vj_str = typeid(VertexXj).name();
    const std::string vk_str = typeid(VertexXk).name();

    std::stringstream suffix;
    suffix << dim_str << '_' << measurement_str << '_' << vi_str << '_'
           << vj_str << '_' << vk_str;

    this->registerBaseFixedSizedEdge<D, E, VertexXi, VertexXj, VertexXk>(
        suffix.str());
  }

  template <int D, typename E, typename... VertexTypes>
  void registerBaseFixedSizedEdge(const std::string& suffix) {
    using CLS = BaseFixedSizedEdge<D, E, VertexTypes...>;

    this->registerBaseEdge<D, E>();

    const std::string base_fixed_size_edge_name = "BaseFixedSizedEdge" + suffix;
    if (registered_edges_.count(base_fixed_size_edge_name) > 0) {
      return;
    }
    registered_edges_.insert(base_fixed_size_edge_name);

    py::class_<CLS, BaseEdge<D, E>>(private_mod_,
                                    base_fixed_size_edge_name.c_str())
        // abstract class type ..."
        .def("compute_numeric_jacobians", &computeNumericJacobians<CLS>)
        .def("jacobian", &CLS::jacobian, "vertex_index"_a)  // int -> Matrix
        .def(
            "create_vertex",
            [](CLS& cls, int i) { return cls.createVertex(i); }, "i"_a,
            py::sig("def create_vertex(self, i: int) -> "
                    "g2opy.OptimizableGraph.OptimizableGraph_Vertex | None"))
        .def(
            "set_jacobian",
            [](CLS& cls, int vertex_index, const py::DRef<const MatrixX>& m) {
              checkJacobian(cls, vertex_index, m.rows(), m.cols());
              MatrixX jacobian = m;
              cls.setJacobian(vertex_index, jacobian);
            },
            "vertex_index"_a, "jacobian"_a)  // int, Matrix ->
        ;
  }

  template <int D, typename E, typename... VertexTypes>
  void registerBaseVariableEdge() {
    this->registerBaseEdge<D, E>();

    using CLS = BaseVariableSizedEdge<D, E>;

    const std::string dim_str = D > 0 ? std::to_string(D) : "Dyn";
    const std::string measurement_str = typeid(E).name();

    std::stringstream base_variable_edge_name;
    base_variable_edge_name << "BaseVariableEdge_" << dim_str << '_'
                            << measurement_str;
    if (registered_edges_.count(base_variable_edge_name.str()) > 0) {
      return;
    }
    registered_edges_.insert(base_variable_edge_name.str());

    py::class_<CLS, BaseEdge<D, E>>(private_mod_,
                                    base_variable_edge_name.str().c_str())
        .def("compute_numeric_jacobians", &computeNumericJacobians<CLS>)
        .def("jacobian", &CLS::jacobian, "vertex_index"_a)  // int -> Matrix
        .def(
            "set_jacobian",
            [](CLS& cls, int vertex_index, const py::DRef<const MatrixX>& m) {
              checkJacobian(cls, vertex_index, m.rows(), m.cols());
              MatrixX jacobian = m;
              cls.setJacobian(vertex_index, jacobian);
            },
            "vertex_index"_a, "jacobian"_a)  // int, Matrix ->
        ;
  }

  template <int D, typename E>
  void registerBaseEdge() {
    using CLS = BaseEdge<D, E>;

    const std::string dim_str = D > 0 ? std::to_string(D) : "Dyn";
    const std::string measurement_str = typeid(E).name();

    std::stringstream base_edge_name;
    base_edge_name << "BaseEdge_" << dim_str << '_' << measurement_str;
    if (registered_edges_.count(base_edge_name.str()) > 0) {
      return;
    }
    registered_edges_.insert(base_edge_name.str());

    using ErrorVector = typename CLS::ErrorVector;
    using InformationType = typename CLS::InformationType;

    auto base_edge = py::class_<CLS, OptimizableGraph::Edge>(
        private_mod_, base_edge_name.str().c_str());
    base_edge.def("chi2", &CLS::chi2)
        .def_prop_rw(
            "error",
            [](const CLS& cls) -> const ErrorVector& { return cls.error(); },
            [](CLS& cls, const ErrorVector& e) { cls.error() = e; })
        .def("information", static_cast<InformationType& (CLS::*)()>(
                                &CLS::information))  // -> InformationType
        .def(
            "set_information",
            [](CLS& edge, const py::DRef<const MatrixX>& info) {
              const Eigen::Index dim = edge.dimension();
              if (dim > 0 && (info.rows() != dim || info.cols() != dim))
                throwShape("information", dim, dim, info.rows(), info.cols());
              edge.setInformation(info);
            },
            "information"_a)  // InformationType ->
        .def("information_identity", &CLS::informationIdentity)

        .def("dimension_at_compile_time", &CLS::dimensionAtCompileTime)
        .def("measurement", &CLS::measurement)  // -> E
        .def("set_measurement", &CLS::setMeasurement, "m"_a,
             py::keep_alive<1, 2>())  // E ->

        .def("rank", &CLS::rank)  // -> int
        .def("initial_estimate", &CLS::initialEstimate, "from_"_a, "to"_a);

    if constexpr (D == -1) {
      base_edge.def("set_dimension", [](CLS& e, int d) { e.setDimension(d); });
    }
  }

 protected:
  [[noreturn]] static void throwShape(const char* name, Eigen::Index rows,
                                      Eigen::Index cols, Eigen::Index got_rows,
                                      Eigen::Index got_cols) {
    std::stringstream msg;
    msg << name << " has to be " << rows << "x" << cols << ", got " << got_rows
        << "x" << got_cols;
    throw py::value_error(msg.str().c_str());
  }

  /**
   * The implementation of the edge in C++, e.g., called by super(). The
   * Jacobians are written to the memory which is mapped, during the
   * optimization, or to the workspace of the edge.
   */
  template <typename EdgeT>
  static bool evaluate(EdgeT& edge, bool withJacobians) {
    checkComplete(edge);
    if (withJacobians && !edge.ensureJacobiansMapped())
      throw py::value_error("Jacobians of the edge could not be mapped");
    // a Python class derived from the edge must not be called again
    if (dynamic_cast<PyEdgeState*>(&edge) == nullptr)
      return edge.evaluate(withJacobians);
    if constexpr (std::is_abstract_v<EdgeT>)
      throw py::type_error("the base class does not implement evaluate()");
    else
      return edge.EdgeT::evaluate(withJacobians);
  }

  template <typename CLS>
  static void computeNumericJacobians(CLS& edge) {
    checkComplete(edge);
    const py::gil_scoped_release release;  // waits for locks of the vertices
    edge.computeNumericJacobians();
  }

  /**
   * Property for the Jacobian of one vertex. The getter returns a read-only
   * copy, as the memory of the Jacobians is only temporarily mapped.
   */
  template <typename Class>
  static void defJacobianOplus(Class& cls, const char* name, int i) {
    using CLS = typename Class::Type;
    cls.def_prop_rw(
        name,
        [i](const CLS& edge) {
          auto* copy = new MatrixX(edge.jacobian(i));
          py::capsule owner(
              copy, [](void* p) noexcept { delete static_cast<MatrixX*>(p); });
          return py::ndarray<py::numpy, const double, py::ndim<2>,
                             py::f_contig>(copy->data(),
                                           {static_cast<size_t>(copy->rows()),
                                            static_cast<size_t>(copy->cols())},
                                           owner);
        },
        [i](CLS& edge, const py::DRef<const MatrixX>& m) {
          checkJacobian(edge, i, m.rows(), m.cols());
          MatrixX jacobian = m;
          edge.setJacobian(i, jacobian);
        },
        // the copy has its own owner
        py::for_getter(py::rv_policy::automatic));
  }

  //! throws instead of running into an assertion or writing out of bounds
  template <typename EdgeT>
  static void checkJacobian(const EdgeT& edge, int i, Eigen::Index rows,
                            Eigen::Index cols) {
    if (i < 0 || static_cast<size_t>(i) >= edge.vertices().size())
      throw py::index_error("vertex index out of range");
    const auto* v =
        static_cast<const OptimizableGraph::Vertex*>(edge.vertices()[i].get());
    if (!v) throw py::value_error("vertex of the edge is not set");
    if (rows != edge.dimension() || cols != v->dimension())
      throwShape("jacobian", edge.dimension(), v->dimension(), rows, cols);
  }

  py::module_& mod_;
  py::module_ private_mod_;

  std::unordered_set<std::string> registered_edges_;
  std::unordered_set<std::string> registered_vertices_;
};
}  // namespace g2o::detail
