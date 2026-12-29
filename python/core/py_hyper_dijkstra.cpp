#include "py_hyper_dijkstra.h"

#include "g2o/core/hyper_dijkstra.h"

namespace g2o {

void delcareHyperDijkstra(py::module_& m) {
  py::class_<HyperDijkstra> cls(m, "HyperDijkstra");

  py::class_<HyperDijkstra::CostFunction>(  // NOLINT
      cls, "HyperDijkstraCostFunction");

  py::class_<HyperDijkstra::TreeAction>(cls, "HyperDijkstraTreeAction")
      .def("perform",
           static_cast<double (HyperDijkstra::TreeAction::*)(
               const std::shared_ptr<HyperGraph::Vertex>&,
               const std::shared_ptr<HyperGraph::Vertex>&,
               const std::shared_ptr<HyperGraph::Edge>&)>(
               &HyperDijkstra::TreeAction::perform),
           "v"_a, "vParent"_a, "e"_a, py::keep_alive<1, 2>(),
           py::keep_alive<1, 3>(), py::keep_alive<1, 4>())
      .def("perform",
           static_cast<double (HyperDijkstra::TreeAction::*)(
               const std::shared_ptr<HyperGraph::Vertex>&,
               const std::shared_ptr<HyperGraph::Vertex>&,
               const std::shared_ptr<HyperGraph::Edge>&, double)>(
               &HyperDijkstra::TreeAction::perform),
           "v"_a, "vParent"_a, "e"_a, "distance"_a, py::keep_alive<1, 2>(),
           py::keep_alive<1, 3>(), py::keep_alive<1, 4>());

  py::class_<HyperDijkstra::AdjacencyMapEntry>(cls,
                                               "HyperDijkstraAdjacencyMapEntry")
      .def(py::init<const std::shared_ptr<HyperGraph::Vertex>&,
                    const std::shared_ptr<HyperGraph::Vertex>&,
                    const std::shared_ptr<HyperGraph::Edge>&, double>(),
           "_child"_a = nullptr, "_parent"_a = nullptr, "_edge"_a = nullptr,
           "_distance"_a = std::numeric_limits<double>::max(),
           py::keep_alive<1, 2>(), py::keep_alive<1, 3>(),
           py::keep_alive<1, 4>())
      .def("child", &HyperDijkstra::AdjacencyMapEntry::child,
           py::sig("def child(self) -> g2opy.HyperGraph.Vertex | None"))
      .def("parent", &HyperDijkstra::AdjacencyMapEntry::parent,
           py::sig("def parent(self) -> g2opy.HyperGraph.Vertex | None"))
      .def("edge", &HyperDijkstra::AdjacencyMapEntry::edge,
           py::sig("def edge(self) -> g2opy.HyperGraph.Edge | None"))
      .def("distance", &HyperDijkstra::AdjacencyMapEntry::distance)
      .def("children", &HyperDijkstra::AdjacencyMapEntry::children);

  cls.def(py::init<const HyperGraph&>(), "g"_a, py::keep_alive<1, 2>());
  cls.def("visited",
          py::overload_cast<>(
              &HyperDijkstra::visited));  // -> HyperGraph::VertexSet&
  cls.def("visited_const",
          py::overload_cast<>(&HyperDijkstra::visited,
                              py::const_));  // -> const HyperGraph::VertexSet&
  cls.def(
      "adjacency_map",
      py::overload_cast<>(&HyperDijkstra::adjacencyMap));  // -> AdjacencyMap&
  cls.def("adjacency_map_const",
          py::overload_cast<>(&HyperDijkstra::adjacencyMap,
                              py::const_));  // -> const AdjacencyMap&
  cls.def(
      "graph", [](const HyperDijkstra& d) { return &d.graph(); },
      py::rv_policy::reference_internal);

  cls.def("shortest_paths",
          static_cast<void (HyperDijkstra::*)(
              const std::shared_ptr<HyperGraph::Vertex>&,
              HyperDijkstra::CostFunction&, double, double, bool, double)>(
              &HyperDijkstra::shortestPaths),
          "v"_a, "cost"_a, "maxDistance"_a = std::numeric_limits<double>::max(),
          "comparisonConditioner"_a = 1e-3, "directed"_a = false,
          "maxEdgeCost"_a = std::numeric_limits<double>::max(),
          py::keep_alive<1, 2>(), py::keep_alive<1, 3>());

  cls.def("shortest_paths",
          static_cast<void (HyperDijkstra::*)(
              HyperGraph::VertexSet&, HyperDijkstra::CostFunction&, double,
              double, bool, double)>(&HyperDijkstra::shortestPaths),
          "vset"_a, "cost"_a,
          "maxDistance"_a = std::numeric_limits<double>::max(),
          "comparisonConditioner"_a = 1e-3, "directed"_a = false,
          "maxEdgeCost"_a = std::numeric_limits<double>::max(),
          py::keep_alive<1, 2>(), py::keep_alive<1, 3>());

  cls.def_static("compute_tree", &HyperDijkstra::computeTree);
  cls.def_static(
      "visit_adjacency_map", &HyperDijkstra::visitAdjacencyMap, "amap"_a,
      "action"_a, "useDistance"_a = false, py::keep_alive<1, 2>(),
      py::keep_alive<1, 3>());  // (AdjacencyMap& amap, TreeAction* action, bool
                                // useDistance=false) -> void

  py::class_<UniformCostFunction, HyperDijkstra::CostFunction>(
      m, "UniformCostFunction")
      .def("__call__", &UniformCostFunction::operator(), "edge"_a, "from_"_a,
           "to"_a, py::keep_alive<1, 2>(), py::keep_alive<1, 3>(),
           py::keep_alive<1, 4>());
}

}  // namespace g2o
