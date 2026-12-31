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


class CallingSuperEdge(g2o.EdgeSE2):
    """Calls the implementation of the base class."""

    def __init__(self):
        super().__init__()
        self.calls = 0

    def evaluate(self, with_jacobians):
        analytic = super().evaluate(with_jacobians)
        if with_jacobians:
            self.calls += 1
            self.seen = [self.jacobian(0), self.jacobian(1)]
        return analytic


@pytest.mark.parametrize("call", ["compute_numeric_jacobians", "compute_jacobians"])
def test_matches_numeric_jacobian(call):
    edge = make_edge(make_optimizer())
    assert_empty(edge)
    edge.compute_error()
    getattr(edge, call)()
    for i, name in enumerate(["jacobian_oplus_xi", "jacobian_oplus_xj"]):
        # the first vertex is fixed, only the analytic Jacobian is computed
        if i == 0 and call == "compute_numeric_jacobians":
            continue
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


@pytest.mark.parametrize("cls", [g2o.EdgeSE2, CallingSuperEdge])
def test_after_optimization(cls):
    optimizer = make_optimizer()
    edge = make_edge(optimizer, cls)
    optimizer.initialize_optimization()
    assert optimizer.optimize(3) == 3
    np.testing.assert_allclose(edge.vertex(1).estimate().to_vector()[2], 0.4)
    assert_empty(edge)
    edge.compute_jacobians()
    np.testing.assert_allclose(edge.jacobian(1), numeric_jacobian(edge, 1), atol=1e-5)
    del optimizer
    gc.collect()
    edge.compute_jacobians()
    assert edge.jacobian(0).shape == (3, 3)


def test_python_edge_calling_super():
    optimizer = make_optimizer()
    edge = make_edge(optimizer, CallingSuperEdge)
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
        def evaluate(self, with_jacobians):
            super().evaluate(False)
            if with_jacobians:
                # calls evaluate(False) of this class
                self.jacobian_oplus_xi = numeric_jacobian(self, 0)
                self.set_jacobian(1, numeric_jacobian(self, 1))
            return True

    optimizer = make_optimizer()
    edge = make_edge(optimizer, Edge)
    optimizer.initialize_optimization()
    assert optimizer.optimize(5) == 5
    assert optimizer.chi2() < 1e-12
    assert_empty(edge)
    # called directly, without the optimization
    assert edge.evaluate(True)
    assert edge.jacobian(0).shape == (3, 3)


def test_python_edge_with_numeric_jacobians():
    class Edge(g2o.EdgeSE2):
        calls = 0

        def evaluate(self, with_jacobians):
            super().evaluate(False)
            self.error = 2 * self.error
            type(self).calls += 1
            return False

    optimizer = make_optimizer()
    edge = make_edge(optimizer, Edge)
    reference = make_edge(make_optimizer())
    reference.compute_error()
    edge.compute_jacobians()
    # once with Jacobians and two per dimension of the vertex which is not fixed
    assert Edge.calls == 7
    np.testing.assert_allclose(edge.error, 2 * np.array(reference.error))
    np.testing.assert_allclose(edge.jacobian(1), numeric_jacobian(edge, 1), atol=1e-5)
    optimizer.initialize_optimization()
    assert optimizer.optimize(5) == 5
    assert optimizer.chi2() < 1e-12


def test_raising_evaluate_releases_the_jacobians():
    class Edge(g2o.EdgeSE2):
        def evaluate(self, with_jacobians):
            super().evaluate(False)
            if with_jacobians:
                self.set_jacobian(1, np.eye(3))
                raise KeyError("linearize")
            return True

    optimizer = make_optimizer()
    edge = make_edge(optimizer, Edge)
    optimizer.initialize_optimization()
    with pytest.raises(Exception, match="linearize"):
        optimizer.optimize(1)
    assert_empty(edge)


@pytest.mark.parametrize("result", [None, 1])
def test_evaluate_not_returning_a_bool(result):
    class Edge(g2o.EdgeSE2):
        def evaluate(self, with_jacobians):
            super().evaluate(with_jacobians)
            return result

    edge = make_edge(make_optimizer(), Edge)
    edge.compute_error()  # the value is ignored without Jacobians
    with pytest.raises(TypeError, match="has to return a bool"):
        edge.compute_jacobians()


@pytest.mark.parametrize("name", ["compute_error", "linearize_oplus"])
def test_edge_with_the_former_interface(name):
    cls = type("Edge", (g2o.EdgeSE2,), {name: lambda self: None})
    edge = make_edge(make_optimizer(), cls)
    with pytest.raises(TypeError, match="evaluate"):
        edge.compute_jacobians()


def test_variable_edge_without_evaluate():
    edge = g2o.VariableVectorXEdge()
    edge.set_dimension(1)
    with pytest.raises(TypeError, match="evaluate"):
        edge.compute_error()


def test_incomplete_edge():
    edge = g2o.EdgeSE2()
    calls = [
        edge.compute_jacobians,
        edge.compute_numeric_jacobians,
        lambda: edge.evaluate(True),
        lambda: edge.evaluate(False),
    ]
    for call in calls:
        with pytest.raises(ValueError, match="vertex"):
            call()
    assert_empty(edge)
