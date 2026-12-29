"""Jacobians of single edges, within and outside of an optimization."""

import gc

import g2opy as g2o
import numpy as np
import pytest


def make_optimizer():
    optimizer = g2o.SparseOptimizer()
    solver = g2o.BlockSolverSE2(g2o.LinearSolverEigenSE2())
    optimizer.set_algorithm(g2o.OptimizationAlgorithmGaussNewton(solver))
    return optimizer


def make_edge(optimizer, cls=None):
    for i, estimate in enumerate([g2o.SE2(0.1, 0.2, 0.3), g2o.SE2(1, 0.5, 0.2)]):
        v = g2o.VertexSE2()
        v.set_id(i)
        v.set_estimate(estimate)
        v.set_fixed(i == 0)
        optimizer.add_vertex(v)
    edge = (cls or g2o.EdgeSE2)()
    edge.set_vertex(0, optimizer.vertex(0))
    edge.set_vertex(1, optimizer.vertex(1))
    edge.set_measurement(g2o.SE2(1, 0, 0.1))
    edge.set_information(np.eye(3))
    optimizer.add_edge(edge)
    return edge


def numeric_jacobian(edge, index, delta=1e-6):
    vertex = edge.vertex(index)
    columns = []
    for d in range(vertex.dimension()):
        errors = []
        for sign in [1, -1]:
            update = np.zeros(vertex.dimension())
            update[d] = sign * delta
            vertex.push()
            vertex.oplus(update)
            edge.compute_error()
            errors.append(np.array(edge.error))
            vertex.pop()
        columns.append((errors[0] - errors[1]) / (2 * delta))
    edge.compute_error()
    return np.stack(columns, axis=1)


def assert_empty(edge):
    for jacobian in [
        edge.jacobian(0),
        edge.jacobian(1),
        edge.jacobian_oplus_xi,
        edge.jacobian_oplus_xj,
    ]:
        assert jacobian.size == 0


class NumericEdge(g2o.EdgeSE2):
    """Calls the implementation of the base class."""

    def __init__(self):
        super().__init__()
        self.calls = 0

    def linearize_oplus(self):
        super().linearize_oplus()
        self.calls += 1
        self.seen = [self.jacobian(0), self.jacobian(1)]


@pytest.mark.parametrize("call", ["linearize_oplus", "compute_jacobians"])
def test_matches_numeric_jacobian(call):
    edge = make_edge(make_optimizer())
    assert_empty(edge)
    edge.compute_error()
    getattr(edge, call)()
    for i, name in enumerate(["jacobian_oplus_xi", "jacobian_oplus_xj"]):
        # the first vertex is fixed, but the Jacobian is computed analytically
        expected = numeric_jacobian(edge, i)
        np.testing.assert_allclose(edge.jacobian(i), expected, atol=1e-5)
        np.testing.assert_array_equal(getattr(edge, name), edge.jacobian(i))


def test_set_without_linearize():
    edge = make_edge(make_optimizer())
    matrix = np.arange(9.0).reshape(3, 3)
    edge.set_jacobian(1, matrix)
    np.testing.assert_array_equal(edge.jacobian(1), matrix)
    edge.jacobian_oplus_xi = matrix + 1
    np.testing.assert_array_equal(edge.jacobian_oplus_xi, matrix + 1)
    np.testing.assert_array_equal(edge.jacobian_oplus_xj, matrix)


def test_property_is_a_read_only_copy():
    edge = make_edge(make_optimizer())
    edge.compute_jacobians()
    xi = edge.jacobian_oplus_xi
    expected = xi.copy()
    with pytest.raises(ValueError, match="read-only"):
        xi[0, 0] = 1
    edge.jacobian_oplus_xi = np.zeros((3, 3))
    np.testing.assert_array_equal(xi, expected)
    del edge
    gc.collect()
    np.testing.assert_array_equal(xi, expected)


@pytest.mark.parametrize("cls", [g2o.EdgeSE2, NumericEdge])
def test_after_optimization(cls):
    optimizer = make_optimizer()
    edge = make_edge(optimizer, cls)
    optimizer.initialize_optimization()
    assert optimizer.optimize(3) == 3
    np.testing.assert_allclose(edge.vertex(1).estimate().to_vector()[2], 0.4)
    assert_empty(edge)
    edge.linearize_oplus()
    edge.compute_error()
    np.testing.assert_allclose(edge.jacobian(1), numeric_jacobian(edge, 1), atol=1e-5)
    del optimizer
    gc.collect()
    edge.compute_jacobians()
    assert edge.jacobian(0).shape == (3, 3)


def test_python_edge_calling_super():
    optimizer = make_optimizer()
    edge = make_edge(optimizer, NumericEdge)
    edge.compute_jacobians()
    assert edge.calls == 1
    np.testing.assert_array_equal(edge.seen[1], edge.jacobian(1))
    optimizer.initialize_optimization()
    assert optimizer.optimize(5) == 5
    assert edge.calls == 6
    assert optimizer.chi2() < 1e-12
    assert_empty(edge)


def test_python_edge_setting_jacobians():
    class Edge(g2o.EdgeSE2):
        def linearize_oplus(self):
            self.jacobian_oplus_xi = numeric_jacobian(self, 0)
            self.set_jacobian(1, numeric_jacobian(self, 1))

    optimizer = make_optimizer()
    edge = make_edge(optimizer, Edge)
    optimizer.initialize_optimization()
    assert optimizer.optimize(5) == 5
    assert optimizer.chi2() < 1e-12
    assert_empty(edge)
    # called directly, without the optimization
    edge.linearize_oplus()
    assert edge.jacobian(0).shape == (3, 3)


def test_raising_linearize_releases_the_jacobians():
    class Edge(g2o.EdgeSE2):
        def linearize_oplus(self):
            self.set_jacobian(1, np.eye(3))
            raise KeyError("linearize")

    optimizer = make_optimizer()
    edge = make_edge(optimizer, Edge)
    optimizer.initialize_optimization()
    with pytest.raises(Exception, match="linearize"):
        optimizer.optimize(1)
    assert_empty(edge)


def test_incomplete_edge():
    edge = g2o.EdgeSE2()
    for call in [edge.linearize_oplus, edge.compute_jacobians]:
        with pytest.raises(ValueError, match="vertex"):
            call()
    assert_empty(edge)
