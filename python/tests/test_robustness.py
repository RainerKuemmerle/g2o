"""Tests for removing vertices, adding graphs and unmapped Hessians."""

# g2o will be available after conftest.py sets sys.path
import gc
import runpy
from pathlib import Path

import g2opy as g2o
import numpy as np
import pytest


def chain(first_id, size):
    optimizer = g2o.SparseOptimizer()
    for i in range(size):
        v = g2o.VertexSE2()
        v.set_id(first_id + i)
        v.set_fixed(i == 0)
        optimizer.add_vertex(v)
        if i == 0:
            continue
        e = g2o.EdgeSE2()
        e.set_vertex(0, optimizer.vertex(first_id + i - 1))
        e.set_vertex(1, v)
        e.set_measurement(g2o.SE2(1, 0, 0))
        e.set_information(np.eye(3))
        optimizer.add_edge(e)
    return optimizer


def set_algorithm(optimizer):
    solver = g2o.BlockSolverX(g2o.LinearSolverEigenX())
    optimizer.set_algorithm(g2o.OptimizationAlgorithmGaussNewton(solver))


def test_remove_vertices():
    optimizer = chain(0, 5)
    vertices = {optimizer.vertex(1), optimizer.vertex(2)}
    assert optimizer.remove_vertices(vertices) == 2
    assert len(optimizer.vertices()) == 3
    assert len(optimizer.edges()) == 1
    assert optimizer.remove_vertices(vertices) == 0


def test_add_graph():
    optimizer = chain(0, 3)
    other = chain(10, 3)
    assert optimizer.add_graph(other)
    assert len(optimizer.vertices()) == 6
    assert sorted(e.internal_id() for e in optimizer.edges()) == [0, 1, 2, 3]

    clashing = chain(0, 3)
    assert not optimizer.add_graph(clashing)
    assert len(clashing.vertices()) == 3
    assert len(optimizer.vertices()) == 6


@pytest.mark.parametrize("vertex_type", [g2o.VertexSE2, g2o.VertexSE3])
def test_hessian_of_new_vertex(vertex_type):
    v = vertex_type()
    assert v.hessian().shape == (0, 0)
    assert not v.solve_direct(0.0)
    assert np.all(v.b() == 0)


def test_hessian_after_destroying_the_optimizer():
    # a vertex created in Python does not keep the optimizer alive
    v = g2o.VertexSE2()
    v.set_id(100)
    optimizer = chain(0, 2)
    set_algorithm(optimizer)
    optimizer.add_vertex(v)
    e = g2o.EdgeSE2()
    e.set_vertex(0, optimizer.vertex(1))
    e.set_vertex(1, v)
    e.set_information(np.eye(3))
    optimizer.add_edge(e)
    optimizer.initialize_optimization()
    assert optimizer.optimize(1) == 1
    assert v.hessian().shape == (3, 3)

    del optimizer, e
    gc.collect()
    assert v.hessian().shape == (0, 0)


def test_hessian_of_vertex_removed_from_the_structure():
    optimizer = chain(0, 3)
    set_algorithm(optimizer)
    optimizer.initialize_optimization()
    optimizer.optimize(1)
    v = optimizer.vertex(1)
    assert v.hessian().shape == (3, 3)

    v.set_fixed(True)
    optimizer.initialize_optimization()
    optimizer.optimize(1)
    assert v.hessian().shape == (0, 0)


def test_circle_fit_example(monkeypatch):
    go = pytest.importorskip("plotly.graph_objects")
    monkeypatch.setattr(go.Figure, "show", lambda self: None)
    np.random.seed(42)
    example = Path(__file__).parent.parent / "examples" / "type_in_python.py"
    runpy.run_path(str(example), run_name="__main__")
