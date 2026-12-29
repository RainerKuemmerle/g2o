#include "py_abstract_graph.h"

#include <cstddef>
#include <filesystem>
#include <fstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "nanobind/stl/filesystem.h"

#include "g2o/core/abstract_graph.h"
#include "g2o/core/io/io_format.h"

namespace g2o {
namespace {

// Converted copies of std::vector members would silently ignore modifications
// and references into them dangle on reallocation. Hence, the elements store
// Python lists, which are converted from / to AbstractGraph on load / save.
struct PyParameter {
  std::string tag;
  HyperGraph::IdType id = 0;
  py::list value;
};

struct PyVertex {
  std::string tag;
  HyperGraph::IdType id = 0;
  py::list estimate;
  py::list additional_values;
  py::list data;
};

struct PyEdge {
  std::string tag;
  py::list ids;
  py::list param_ids;
  py::list measurement;
  py::list information;
  py::list additional_values;
  int level = 0;
  py::list data;
};

struct PyGraph {
  py::list fixed;
  py::list parameters;
  py::list vertices;
  py::list edges;
};

using Data = AbstractGraph::AbstractData;

[[noreturn]] void throwType(const char* name) {
  const std::string msg = std::string("invalid type of an entry in ") + name;
  throw py::type_error(msg.c_str());
}

//! convert a list of numbers
template <typename T>
std::vector<T> toVector(const py::list& list, const char* name) {
  std::vector<T> result;
  result.reserve(py::len(list));
  for (py::handle item : list) {
    T value;
    if (!py::try_cast<T>(item, value)) throwType(name);
    result.push_back(value);
  }
  return result;
}

//! the object held by a list entry
template <typename T>
T& element(py::handle item, const char* name) {
  if (!py::isinstance<T>(item)) throwType(name);
  return py::cast<T&>(item);
}

std::vector<Data> toData(const py::list& list) {
  std::vector<Data> result;
  result.reserve(py::len(list));
  for (py::handle item : list) result.push_back(element<Data>(item, "data"));
  return result;
}

template <typename T>
py::list toList(const std::vector<T>& values) {
  py::list result;
  for (const auto& value : values) result.append(py::cast(value));
  return result;
}

AbstractGraph toGraph(const PyGraph& graph) {
  AbstractGraph result;
  result.fixed() = toVector<HyperGraph::IdType>(graph.fixed, "fixed");
  for (py::handle item : graph.parameters) {
    const auto& p = element<PyParameter>(item, "parameters");
    result.parameters().emplace_back(p.tag, p.id,
                                     toVector<double>(p.value, "value"));
  }
  for (py::handle item : graph.vertices) {
    const auto& v = element<PyVertex>(item, "vertices");
    auto& added = result.vertices().emplace_back(
        v.tag, v.id, toVector<double>(v.estimate, "estimate"), toData(v.data));
    added.additional_values =
        toVector<double>(v.additional_values, "additional_values");
  }
  for (py::handle item : graph.edges) {
    const auto& e = element<PyEdge>(item, "edges");
    auto& added = result.edges().emplace_back(
        e.tag, toVector<HyperGraph::IdType>(e.ids, "ids"),
        toVector<double>(e.measurement, "measurement"),
        toVector<double>(e.information, "information"),
        toVector<HyperGraph::IdType>(e.param_ids, "param_ids"), e.level,
        toData(e.data));
    added.additional_values =
        toVector<double>(e.additional_values, "additional_values");
  }
  return result;
}

//! replace the content of the lists, the lists themselves are kept
void assignGraph(PyGraph& graph, const AbstractGraph& source) {
  for (py::list* list :
       {&graph.fixed, &graph.parameters, &graph.vertices, &graph.edges})
    list->attr("clear")();
  for (const auto id : source.fixed()) graph.fixed.append(py::cast(id));
  for (const auto& p : source.parameters())
    graph.parameters.append(
        py::cast(PyParameter{p.tag, p.id, toList(p.value)}));
  for (const auto& v : source.vertices())
    graph.vertices.append(
        py::cast(PyVertex{v.tag, v.id, toList(v.estimate),
                          toList(v.additional_values), toList(v.data)}));
  for (const auto& e : source.edges())
    graph.edges.append(
        py::cast(PyEdge{e.tag, toList(e.ids), toList(e.param_ids),
                        toList(e.measurement), toList(e.information),
                        toList(e.additional_values), e.level, toList(e.data)}));
}

//! assign the tags of the source to the elements and their data
template <typename PyElement, typename Element>
void assignTags(py::list& list, const std::vector<Element>& source) {
  size_t i = 0;
  for (py::handle item : list) {
    auto& target = py::cast<PyElement&>(item);
    target.tag = source[i].tag;
    size_t j = 0;
    for (py::handle data : target.data)
      py::cast<Data&>(data).tag = source[i].data[j++].tag;
    ++i;
  }
}

//! a property for a list, assigning copies the given iterable into a new list
template <typename T>
void defList(py::class_<T>& cls, const char* name, py::list T::* member,
             const char* type) {
  const std::string prop(name);
  const std::string getter = "def " + prop + "(self) -> list[" + type + "]";
  const std::string setter = "def " + prop +
                             "(self, arg: collections.abc.Iterable[" + type +
                             "], /) -> None";
  // nanobind copies the signatures
  cls.def_prop_rw(
      name, [member](const T& self) { return self.*member; },
      [member](T& self, py::handle value) { self.*member = py::list(value); },
      py::for_getter(py::sig(getter.c_str())),
      py::for_setter(py::sig(setter.c_str())));
}

}  // namespace

void declareAbstractGraph(py::module_& m) {
  py::class_<PyGraph> cls(m, "AbstractGraph");

  py::class_<Data>(cls, "AbstractData")
      .def(py::init<>())
      .def(py::init<std::string, std::string>(), "tag"_a, "data"_a)
      .def_rw("tag", &Data::tag)
      .def_rw("data", &Data::data);

  py::class_<PyParameter> parameter(cls, "AbstractParameter");
  parameter
      .def(
          "__init__",
          [](PyParameter* self, const std::string& tag, HyperGraph::IdType id,
             py::handle value) {
            new (self) PyParameter{tag, id, py::list(value)};
          },
          "tag"_a = "", "id"_a = 0, "value"_a = py::tuple(),
          py::sig("def __init__(self, tag: str = '', id: int = 0, "
                  "value: collections.abc.Iterable[float] = ()) -> None"))
      .def_rw("tag", &PyParameter::tag)
      .def_rw("id", &PyParameter::id);
  defList(parameter, "value", &PyParameter::value, "float");

  py::class_<PyVertex> vertex(cls, "AbstractVertex");
  vertex
      .def(
          "__init__",
          [](PyVertex* self, const std::string& tag, HyperGraph::IdType id,
             py::handle estimate, py::handle data) {
            new (self) PyVertex{tag, id, py::list(estimate), py::list(),
                                py::list(data)};
          },
          "tag"_a = "", "id"_a = 0, "estimate"_a = py::tuple(),
          "data"_a = py::tuple(),
          py::sig("def __init__(self, tag: str = '', id: int = 0, "
                  "estimate: collections.abc.Iterable[float] = (), "
                  "data: "
                  "collections.abc.Iterable[g2opy.AbstractGraph.AbstractData] "
                  "= ()) -> None"))
      .def_rw("tag", &PyVertex::tag)
      .def_rw("id", &PyVertex::id);
  defList(vertex, "estimate", &PyVertex::estimate, "float");
  defList(vertex, "additional_values", &PyVertex::additional_values, "float");
  defList(vertex, "data", &PyVertex::data, "g2opy.AbstractGraph.AbstractData");

  py::class_<PyEdge> edge(cls, "AbstractEdge");
  edge.def(
          "__init__",
          [](PyEdge* self, const std::string& tag, py::handle ids,
             py::handle measurement, py::handle information,
             py::handle param_ids, int level, py::handle data) {
            new (self) PyEdge{tag,
                              py::list(ids),
                              py::list(param_ids),
                              py::list(measurement),
                              py::list(information),
                              py::list(),
                              level,
                              py::list(data)};
          },
          "tag"_a = "", "ids"_a = py::tuple(), "measurement"_a = py::tuple(),
          "information"_a = py::tuple(), "param_ids"_a = py::tuple(),
          "level"_a = 0, "data"_a = py::tuple(),
          py::sig(
              "def __init__(self, tag: str = '', "
              "ids: collections.abc.Iterable[int] = (), "
              "measurement: collections.abc.Iterable[float] = (), "
              "information: collections.abc.Iterable[float] = (), "
              "param_ids: collections.abc.Iterable[int] = (), level: int = 0, "
              "data: "
              "collections.abc.Iterable[g2opy.AbstractGraph.AbstractData] = "
              "()) -> None"))
      .def_rw("tag", &PyEdge::tag)
      .def_rw("level", &PyEdge::level);
  defList(edge, "ids", &PyEdge::ids, "int");
  defList(edge, "param_ids", &PyEdge::param_ids, "int");
  defList(edge, "measurement", &PyEdge::measurement, "float");
  defList(edge, "information", &PyEdge::information, "float");
  defList(edge, "additional_values", &PyEdge::additional_values, "float");
  defList(edge, "data", &PyEdge::data, "g2opy.AbstractGraph.AbstractData");

  cls.def(py::init<>())
      .def(
          "fixed", [](const PyGraph& g) { return g.fixed; },
          py::sig("def fixed(self) -> list[int]"))
      .def(
          "parameters", [](const PyGraph& g) { return g.parameters; },
          py::sig("def parameters(self) -> "
                  "list[g2opy.AbstractGraph.AbstractParameter]"))
      .def(
          "vertices", [](const PyGraph& g) { return g.vertices; },
          py::sig(
              "def vertices(self) -> list[g2opy.AbstractGraph.AbstractVertex]"))
      .def(
          "edges", [](const PyGraph& g) { return g.edges; },
          py::sig("def edges(self) -> list[g2opy.AbstractGraph.AbstractEdge]"))
      .def("clear", [](PyGraph& g) { assignGraph(g, AbstractGraph()); })
      .def(
          "rename_tags",
          [](PyGraph& g,
             const std::unordered_map<std::string, std::string>& tag_mapping) {
            AbstractGraph graph = toGraph(g);
            graph.renameTags(tag_mapping);
            assignTags<PyVertex>(g.vertices, graph.vertices());
            assignTags<PyEdge>(g.edges, graph.edges());
            size_t i = 0;
            for (py::handle item : g.parameters)
              py::cast<PyParameter&>(item).tag = graph.parameters()[i++].tag;
          },
          "tag_mapping"_a)
      .def(
          "load",
          [](PyGraph& g, const std::filesystem::path& filename,
             io::Format format) {
            std::ifstream ifs(filename, format == io::Format::kBinary
                                            ? std::ios::in | std::ios::binary
                                            : std::ios::in);
            if (!ifs) return false;
            AbstractGraph graph;
            if (!graph.load(ifs, format)) return false;
            assignGraph(g, graph);
            return true;
          },
          "filename"_a, "format"_a = io::Format::kG2O)
      .def(
          "save",
          [](const PyGraph& g, const std::filesystem::path& filename,
             io::Format format) {
            // convert first, a failure must not truncate the file
            const AbstractGraph graph = toGraph(g);
            std::ofstream ofs(filename, format == io::Format::kBinary
                                            ? std::ios::out | std::ios::binary
                                            : std::ios::out);
            return ofs && graph.save(ofs, format) && ofs.flush().good();
          },
          "filename"_a, "format"_a = io::Format::kG2O);
}

}  // end namespace g2o
