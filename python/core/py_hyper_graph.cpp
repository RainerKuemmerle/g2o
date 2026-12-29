#include "py_hyper_graph.h"

#include "g2opy.h"

#include "g2o/core/hyper_graph.h"

namespace g2o {

void declareHyperGraph(py::module_& m) {
  py::class_<HyperGraph> cls(m, "HyperGraph");

  py::enum_<HyperGraph::HyperGraphElementType>(cls, "HyperGraphElementType",
                                               "enum.Enum")
      .value("HGET_VERTEX", HyperGraph::HyperGraphElementType::kHgetVertex)
      .value("HGET_EDGE", HyperGraph::HyperGraphElementType::kHgetEdge)
      .value("HGET_PARAMETER",
             HyperGraph::HyperGraphElementType::kHgetParameter)
      .value("HGET_CACHE", HyperGraph::HyperGraphElementType::kHgetCache)
      .value("HGET_DATA", HyperGraph::HyperGraphElementType::kHgetData)
      .value("HGET_NUM_ELEMS", HyperGraph::HyperGraphElementType::kHgetNumElems)
      .export_values();

  py::enum_<HyperGraph::HyperGraphDefaultIds>(cls, "HyperGraphDefaultIds",
                                              "enum.Enum")
      .value("UnassignedId", HyperGraph::HyperGraphDefaultIds::kUnassignedId)
      .value("InvalidId", HyperGraph::HyperGraphDefaultIds::kInvalidId)
      .export_values();

  py::class_<HyperGraph::HyperGraphElement>(cls,  // NOLINT
                                            "HyperGraphElement");

  py::class_<HyperGraph::Data, HyperGraph::HyperGraphElement>(cls, "Data")
      //.def(py::init<>())   // invalid new-expression of abstract class
      .def("element_type",
           &HyperGraph::Data::elementType)  // virtual, -> HyperGraphElementType
      ;

  py::class_<HyperGraph::DataContainer>(cls, "DataContainer")
      .def(py::init<>())
      .def("user_data", static_cast<HyperGraph::DataContainer::DataVector& (
                            HyperGraph::DataContainer::*)()>(
                            &HyperGraph::DataContainer::userData))
      .def("set_user_data", &HyperGraph::DataContainer::setUserData, "obs"_a,
           py::keep_alive<1, 2>())  // Data* -> void
      .def("add_user_data", &HyperGraph::DataContainer::addUserData, "obs"_a,
           py::keep_alive<1, 2>())  // Data* -> void
      ;

  // typedef std::set<Edge*>                           EdgeSet;
  // typedef std::set<Vertex*>                         VertexSet;
  // typedef std::unordered_map<int, Vertex*>     VertexIDMap;
  // typedef std::vector<Vertex*>                      VertexContainer;
  // automatically convert python type, by COPY data

  // py::bind_set<std::set<HyperGraph::Edge*>>(cls, "EdgeSet");

  py::class_<HyperGraph::Vertex, HyperGraph::HyperGraphElement>(cls, "Vertex")
      .def(py::init<HyperGraph::IdType>(), "id"_a = HyperGraph::kUnassignedId)
      .def("id", &HyperGraph::Vertex::id)  // -> int
      .def("set_id", &HyperGraph::Vertex::setId,
           "id"_a)  // int -> void
      .def("element_type",
           &HyperGraph::Vertex::elementType)  // virtual, ->
                                              // HyperGraphElementType
      ;

  py::class_<HyperGraph::Edge, HyperGraph::HyperGraphElement>(cls, "Edge")
      .def(py::init<HyperGraph::IdType>(), "id"_a = HyperGraph::kInvalidId)
      .def("resize", &HyperGraph::Edge::resize,
           "size"_a)  // virtual, size_t -> void
      .def(
          "vertices",
          static_cast<HyperGraph::VertexContainer& (HyperGraph::Edge::*)()>(
              &HyperGraph::Edge::vertices),
          py::sig("def vertices(self) -> list[g2opy.HyperGraph.Vertex | None]"))
      .def(
          "vertex",
          static_cast<std::shared_ptr<HyperGraph::Vertex> (HyperGraph::Edge::*)(
              size_t)>(&HyperGraph::Edge::vertex),
          "i"_a,
          py::sig("def vertex(self, i: int) -> g2opy.HyperGraph.Vertex | None"))
      .def("set_vertex", &HyperGraph::Edge::setVertex, "i"_a, "v"_a,
           py::keep_alive<1, 2>())  // (size_t, Vertex*) -> void

      .def("id", &HyperGraph::Edge::id)  // -> int
      .def("set_id", &HyperGraph::Edge::setId,
           "id"_a)  // int -> void
      .def("element_type",
           &HyperGraph::Edge::elementType)  // virtual, -> HyperGraphElementType
      .def("num_undefined_vertices",
           &HyperGraph::Edge::numUndefinedVertices)  // -> int
      ;

  py::class_<HyperGraph::VertexIDEdges>(cls, "VertexIDEdges")
      .def(py::init<>())
      .def(
          "lookup",
          [](const HyperGraph::VertexIDEdges& self, HyperGraph::IdType id) {
            // the iterator is only valid if the vertex has edges
            std::vector<std::shared_ptr<HyperGraph::Edge>> edges;
            const auto [it, found] = self.lookup(id);
            if (found) edges = it->second;
            return edges;
          },
          "id"_a, "The edges connected to the vertex with the given ID")
      .def("hash_of_graph", &HyperGraph::VertexIDEdges::hashOfGraph);

  cls.def(py::init<>());
  cls.def(
      "vertex",
      static_cast<std::shared_ptr<HyperGraph::Vertex> (HyperGraph::*)(
          HyperGraph::IdType)>(&HyperGraph::vertex),
      "id"_a,
      py::sig("def vertex(self, id: int) -> g2opy.HyperGraph.Vertex | None"));

  cls.def("create_vertex_edge_lookup", &HyperGraph::createVertexEdgeLookup);
  cls.def("remove_vertex", &HyperGraph::removeVertex,
          "v"_a);  // virtual, (Vertex*) -> bool
  cls.def("remove_vertices", &HyperGraph::removeVertices, "vertices"_a);
  cls.def("remove_edge", &HyperGraph::removeEdge,
          "e"_a);                        // virtual, Edge* -> bool
  cls.def("clear", &HyperGraph::clear);  // virtual, ->void

  cls.def("vertices", static_cast<HyperGraph::VertexIDMap& (HyperGraph::*)()>(
                          &HyperGraph::vertices));
  cls.def("edges", static_cast<HyperGraph::EdgeSet& (HyperGraph::*)()>(
                       &HyperGraph::edges));

  cls.def("add_vertex", &HyperGraph::addVertex, "v"_a,
          py::keep_alive<1, 2>());  // virtual, Vertex* -> bool
  cls.def("add_edge", &HyperGraph::addEdge, "e"_a,
          py::keep_alive<1, 2>());  // virtual, Edge* -> bool
  cls.def("set_edge_vertex", &HyperGraph::setEdgeVertex, "e"_a, "pos"_a, "v"_a,
          py::keep_alive<1, 2>(),
          py::keep_alive<1, 4>());  // virtual, (Edge*, int, Vertex*) -> bool
  cls.def("change_id", &HyperGraph::changeId, "v"_a,
          "new_id"_a);  // virtual, (Vertex*, int) -> bool
  cls.def("hash", &HyperGraph::hash);
}

}  // end namespace g2o
