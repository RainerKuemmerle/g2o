"""The signatures of the module, as used to generate type stubs."""

import ast
import re
import types
import typing

import g2opy as g2o
import numpy as np
import pytest


def functions(scope, prefix, seen):
    """Yield the name and the signatures of all functions of the module."""
    for name, value in vars(scope).items():
        qualified = f"{prefix}.{name}"
        if isinstance(value, type):
            if value.__module__.startswith("g2opy") and value not in seen:
                seen.add(value)
                yield from functions(value, qualified, seen)
        elif isinstance(value, types.ModuleType):
            if value.__name__.startswith("g2opy"):
                yield from functions(value, qualified, seen)
        else:
            if isinstance(value, staticmethod):
                value = value.__func__
            accessors = [value]
            if isinstance(value, property):
                accessors = [value.fget, value.fset]
            for accessor in accessors:
                for signature in getattr(accessor, "__nb_signature__", ()):
                    yield qualified, signature[0]


def test_signatures_are_valid_python():
    checked = 0
    invalid = []
    for name, signature in functions(g2o, "g2opy", set()):
        checked += 1
        # nanobind marks default values with a backslash
        source = re.sub(r"\\[0-9=]?", "None", signature.split("\n")[-1])
        # the runtime notation of arrays is only understood by the stubgen
        source = re.sub(r"(ndarray)\[[^\]]*\]", r"\1", source)
        # the accessors of a property have no name
        source = source.replace("def (", "def _(")
        try:
            ast.parse(source + ": ...")
        except SyntaxError:
            invalid.append(f"{name}: {signature}")
        if "::" in signature:
            invalid.append(f"{name}: {signature}")
    assert checked > 500
    assert not invalid, "\n".join(invalid)


@pytest.mark.parametrize(
    "function",
    [
        g2o.HyperGraph.vertex,
        g2o.HyperGraph.Edge.vertex,
        g2o.OptimizableGraph.vertex,
        g2o.OptimizableGraph.parameter,
        g2o.SparseOptimizer.find_active_vertex,
        g2o.SparseOptimizer.find_active_edge,
        g2o.SparseOptimizer.find_gauge,
        g2o.SparseOptimizer.algorithm,
        g2o.Factory.construct,
        g2o.ParameterContainer.get_parameter,
        g2o.G2OBatchStatistics.global_stats,
        g2o.SparseBlockMatrixX.block,
    ],
)
def test_optional_return_is_declared(function):
    assert function.__nb_signature__[0][0].endswith("| None")


def test_none_is_returned():
    optimizer = g2o.SparseOptimizer()
    assert optimizer.vertex(0) is None
    assert optimizer.parameter(0) is None
    assert optimizer.find_gauge() is None
    assert optimizer.algorithm() is None
    assert optimizer.solver() is None
    assert optimizer.find_active_vertex(g2o.VertexSE2()) is None
    assert optimizer.find_active_edge(g2o.EdgeSE2()) is None
    assert g2o.HyperGraph().vertex(0) is None
    edge = g2o.EdgeSE2()
    assert edge.vertex(0) is None
    assert edge.vertices() == [None, None]
    assert edge.robust_kernel() is None
    assert edge.create_vertex(2) is None
    assert g2o.ParameterContainer().get_parameter(0) is None
    assert g2o.ParameterContainer().detach_parameter(0) is None
    assert g2o.Factory.instance().construct("unknown") is None
    assert g2o.Factory.instance().knows_tag("unknown") == (False, None)
    entry = g2o.HyperDijkstra.HyperDijkstraAdjacencyMapEntry()
    assert (entry.child(), entry.parent(), entry.edge()) == (None, None, None)
    entry = g2o.EstimatePropagator.EstimatePropagatorAdjacencyMapEntry()
    assert (entry.child(), entry.edge()) == (None, None)


def test_known_tag():
    known, kind = g2o.Factory.instance().knows_tag("VERTEX_SE2")
    assert known and kind == g2o.HyperGraph.HGET_VERTEX


def test_vertex_edge_lookup():
    graph = g2o.OptimizableGraph()
    for i in range(3):
        v = g2o.VertexSE2()
        v.set_id(i)
        graph.add_vertex(v)
    edge = g2o.EdgeSE2()
    edge.set_vertex(0, graph.vertex(0))
    edge.set_vertex(1, graph.vertex(1))
    graph.add_edge(edge)
    lookup = graph.create_vertex_edge_lookup()
    assert lookup.lookup(0) == [edge]
    assert lookup.lookup(2) == []
    assert lookup.lookup(42) == []
    assert g2o.HyperGraph.VertexIDEdges().lookup(0) == []


@pytest.mark.parametrize(
    "cls", ["EstimatePropagatorCost", "EstimatePropagatorCostOdometry"]
)
def test_cost_name(cls):
    name = getattr(g2o, cls)(g2o.SparseOptimizer()).name()
    assert isinstance(name, str) and name


def test_cost_name_of_python_class():
    class Cost(g2o.EstimatePropagatorCostBase):
        suffix = "cost"

        def name(self):
            # not a constant, i.e., the string is only referenced by C++
            return f"my {self.suffix}"

    cost = Cost()
    assert g2o.EstimatePropagatorCostBase.name(cost) == "my cost"


def test_terminate_action():
    optimizer = g2o.SparseOptimizer()
    action = g2o.SparseOptimizerTerminateAction()
    parameters = g2o.HyperGraphAction.ParametersIteration(-1)
    assert parameters.iteration == -1
    for iteration in [-1, 0, 1]:
        parameters.iteration = iteration
        assert action(optimizer, parameters) is True
    with pytest.raises(TypeError):
        action(optimizer, g2o.HyperGraphAction.Parameters())
    with pytest.raises(TypeError):
        action(g2o.OptimizableGraph(), parameters)


def test_camera_parameter():
    offset = g2o.Isometry3d(np.eye(3), np.array([1.0, 2, 3]))
    camera = g2o.CameraWithOffset(offset, 100, 200, 30, 40)
    parameter = g2o.ParameterCamera()
    parameter.set_param(camera)
    result = parameter.param()
    np.testing.assert_allclose(result.kcam(), [[100, 0, 30], [0, 200, 40], [0, 0, 1]])
    np.testing.assert_allclose(result.inv_kcam() @ result.kcam(), np.eye(3))
    np.testing.assert_allclose(result.offset().translation(), [1, 2, 3])


def test_abstract_graph_types():
    graph = g2o.AbstractGraph()
    graph.vertices().append(g2o.AbstractGraph.AbstractVertex("V", 0, [1.0]))
    assert isinstance(graph.vertices()[0], g2o.AbstractGraph.AbstractVertex)
    getter = g2o.AbstractGraph.AbstractVertex.estimate.fget
    assert typing.cast(tuple, getter.__nb_signature__)[0][0].endswith("list[float]")


def test_compute_marginals_and_batch_statistics():
    optimizer = g2o.SparseOptimizer()
    solver = g2o.BlockSolverSE2(g2o.LinearSolverEigenSE2())
    optimizer.set_algorithm(g2o.OptimizationAlgorithmGaussNewton(solver))
    for i in range(2):
        v = g2o.VertexSE2()
        v.set_id(i)
        v.set_fixed(i == 0)
        optimizer.add_vertex(v)
    edge = g2o.EdgeSE2()
    edge.set_vertex(0, optimizer.vertex(0))
    edge.set_vertex(1, optimizer.vertex(1))
    edge.set_information(np.eye(3))
    optimizer.add_edge(edge)
    optimizer.set_compute_batch_statistics(True)
    optimizer.initialize_optimization()
    optimizer.optimize(1)
    spinv, ok = optimizer.compute_marginals(optimizer.vertex(1))
    assert ok is True and isinstance(spinv, g2o.SparseBlockMatrixX)
    assert spinv.block(0, 0).shape == (3, 3)
    assert g2o.SparseBlockMatrixX.block.__nb_signature__[0][0].endswith("| None")
    statistics = optimizer.batch_statistics()
    assert isinstance(statistics[0], g2o.G2OBatchStatistics)
