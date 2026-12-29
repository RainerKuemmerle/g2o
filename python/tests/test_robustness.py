"""Tests for adding graphs."""

# g2o will be available after conftest.py sets sys.path
import g2opy as g2o
import numpy as np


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
