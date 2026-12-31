"""Tests for constructors, the factory and matrix arguments."""

import g2opy as g2o
import numpy as np
import pytest


def rot2(angle):
    c, s = np.cos(angle), np.sin(angle)
    return np.array([[c, -s], [s, c]])


def rot3(angle):
    """rotation about the z axis"""
    result = np.eye(3)
    result[:2, :2] = rot2(angle)
    return result


def wxyz(q):
    return [q.w(), q.x(), q.y(), q.z()]


# a rotation by 0.6 about z, as (w, x, y, z)
QUAT = [np.cos(0.3), 0, 0, np.sin(0.3)]


class TestQuaternion:
    def test_default(self):
        assert wxyz(g2o.Quaternion()) == [1, 0, 0, 0]

    def test_scalars_are_wxyz(self):
        assert wxyz(g2o.Quaternion(1, 2, 3, 4)) == [1, 2, 3, 4]
        assert wxyz(g2o.Quaternion(w=1, x=2, y=3, z=4)) == [1, 2, 3, 4]

    @pytest.mark.parametrize("dtype", [np.float64, np.int64])
    def test_vector_is_xyzw(self, dtype):
        q = g2o.Quaternion(np.array([2, 3, 4, 1], dtype=dtype))
        assert wxyz(q) == [1, 2, 3, 4]

    @pytest.mark.parametrize("order", ["C", "F"])
    def test_from_rotations(self, order):
        matrix = np.array(rot3(0.6), order=order)
        for q in [
            g2o.Quaternion(matrix),
            g2o.Quaternion(g2o.AngleAxis(0.6, np.array([0, 0, 1.0]))),
            g2o.Quaternion(g2o.Quaternion(*QUAT)),
        ]:
            np.testing.assert_allclose(wxyz(q), QUAT, atol=1e-12)

    def test_integer_matrix(self):
        matrix = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        np.testing.assert_allclose(g2o.Quaternion(matrix).matrix(), matrix, atol=1e-12)

    def test_wrong_shape(self):
        with pytest.raises(TypeError):
            g2o.Quaternion(np.eye(4))


class TestRotation2d:
    @pytest.mark.parametrize("angle", [0.3, 1, np.int64(1)])
    def test_angle(self, angle):
        assert g2o.Rotation2d(angle).angle() == pytest.approx(float(angle))

    @pytest.mark.parametrize("order", ["C", "F"])
    def test_matrix_and_copy(self, order):
        rotation = g2o.Rotation2d(np.array(rot2(0.3), order=order))
        assert rotation.angle() == pytest.approx(0.3)
        assert g2o.Rotation2d(rotation).angle() == pytest.approx(0.3)

    def test_default(self):
        assert g2o.Rotation2d().angle() == 0


class TestAngleAxis:
    def test_default(self):
        assert g2o.AngleAxis().angle() == 0

    @pytest.mark.parametrize("order", ["C", "F"])
    def test_overloads(self, order):
        axis = np.array([0, 0, 1])  # integers are converted
        first = g2o.AngleAxis(0.6, axis)
        for aa in [
            first,
            g2o.AngleAxis(first),
            g2o.AngleAxis(g2o.Quaternion(*QUAT)),
            g2o.AngleAxis(np.array(rot3(0.6), order=order)),
        ]:
            assert aa.angle() == pytest.approx(0.6)
            np.testing.assert_allclose(aa.axis(), axis, atol=1e-12)


@pytest.mark.parametrize("dim", [2, 3])
class TestIsometry:
    @staticmethod
    def expected(dim):
        matrix = np.eye(dim + 1)
        matrix[:dim, :dim] = rot2(0.6) if dim == 2 else rot3(0.6)
        matrix[:dim, dim] = [1, 2, 3][:dim]
        return matrix

    @staticmethod
    def cls(dim):
        return g2o.Isometry2d if dim == 2 else g2o.Isometry3d

    @pytest.mark.parametrize("order", ["C", "F"])
    def test_overloads(self, dim, order):
        cls, expected = self.cls(dim), self.expected(dim)
        r, t = expected[:dim, :dim], expected[:dim, dim]
        for iso in [
            cls(np.array(expected, order=order)),
            cls(np.array(expected[:dim], order=order)),
            cls(np.array(r, order=order), t),
            cls(r, t.reshape(dim, 1)),
            cls(r, t.astype(np.int64)),
            cls(g2o.Quaternion(*QUAT), t),
            cls(cls(expected)),
        ]:
            np.testing.assert_allclose(iso.matrix(), expected, atol=1e-12)

    def test_default_and_setters(self, dim):
        iso = self.cls(dim)()
        np.testing.assert_array_equal(iso.matrix(), np.eye(dim + 1))
        iso.set_translation(np.array([[7]] * dim))
        np.testing.assert_array_equal(iso.translation(), [7] * dim)
        iso.set_translation(np.array([1, 2, 3][:dim]))
        iso.set_rotation(g2o.Quaternion(*QUAT))
        np.testing.assert_allclose(iso.matrix(), self.expected(dim), atol=1e-12)

    def test_wrong_translation(self, dim):
        with pytest.raises(TypeError):
            self.cls(dim)(np.eye(dim), np.zeros(dim + 1))
        with pytest.raises(ValueError, match="vector"):
            self.cls(dim)().set_translation(np.zeros((dim, 2)))
        with pytest.raises(ValueError, match="vector"):
            self.cls(dim)(np.eye(dim), np.zeros((dim, 2)))


KERNELS = [
    "Huber",
    "PseudoHuber",
    "Cauchy",
    "GemanMcClure",
    "Welsch",
    "Fair",
    "Tukey",
    "Saturated",
    "DCS",
]


@pytest.mark.parametrize("name", KERNELS)
def test_robust_kernel(name):
    cls = getattr(g2o, "RobustKernel" + name)
    assert cls().delta() == 1
    assert cls(2.5).delta() == 2.5
    assert cls(delta=2).delta() == 2


def test_robust_kernel_scale_delta():
    kernel = g2o.RobustKernelHuber(2)
    assert g2o.RobustKernelScaleDelta().kernel() is None
    assert g2o.RobustKernelScaleDelta(3.0).delta() == 3
    scaled = g2o.RobustKernelScaleDelta(kernel, 4.0)
    assert scaled.kernel() is kernel
    assert scaled.delta() == 4


def test_camera_parameters():
    g2o.CameraParameters()
    for point in [np.array([320.0, 240.0]), np.array([320, 240])]:
        camera = g2o.CameraParameters(500, point, 0.1)
        np.testing.assert_allclose(camera.cam_map(np.array([0.1, 0.2, 1])), [370, 340])
    camera = g2o.CameraParameters(
        focal_length=1, principle_point=np.zeros(2), baseline=0
    )
    np.testing.assert_allclose(camera.cam_map(np.array([2.0, 4, 2])), [1, 2])


@pytest.mark.parametrize("name", ["Simulator2D", "Simulator3D"])
def test_simulator_constructors(name):
    if not hasattr(g2o, name):
        pytest.skip("simulator not built")
    config = getattr(g2o, name + "Config")()
    config.sim_steps = 17
    assert getattr(g2o, name)(config).config.sim_steps == 17
    getattr(g2o, name)()


class TestFactory:
    def test_construct_and_optimize(self):
        factory = g2o.Factory.instance()
        optimizer = g2o.SparseOptimizer()
        solver = g2o.BlockSolverSE2(g2o.LinearSolverEigenSE2())
        optimizer.set_algorithm(g2o.OptimizationAlgorithmGaussNewton(solver))
        for i in range(2):
            v = factory.construct("VERTEX_SE2")
            assert type(v) is g2o.VertexSE2
            v.set_id(i)
            v.set_fixed(i == 0)
            assert optimizer.add_vertex(v)
        e = factory.construct("EDGE_SE2")
        assert type(e) is g2o.EdgeSE2
        e.set_vertex(0, optimizer.vertex(0))
        e.set_vertex(1, optimizer.vertex(1))
        e.set_measurement(g2o.SE2(1, 2, 0.3))
        e.set_information(np.eye(3))
        assert optimizer.add_edge(e)
        optimizer.initialize_optimization()
        optimizer.optimize(5)
        np.testing.assert_allclose(
            optimizer.vertex(1).estimate().to_vector(), [1, 2, 0.3]
        )

    def test_parameter(self):
        p = g2o.Factory.instance().construct("PARAMS_SE2OFFSET")
        assert type(p) is g2o.ParameterSE2Offset

    def test_unknown(self):
        assert g2o.Factory.instance().construct("NOT_A_TYPE") is None

    def test_all_types(self):
        factory = g2o.Factory.instance()
        for tag in factory.known_types():
            kind = factory.type_info(tag).element_type_bit
            expected = {
                0: g2o.OptimizableGraph.OptimizableGraph_Vertex,
                1: g2o.OptimizableGraph.OptimizableGraph_Edge,
                2: g2o.Parameter,
                4: g2o.HyperGraph.Data,
            }.get(kind)
            if expected is None:  # caches are not available in Python
                with pytest.raises(TypeError, match=tag):
                    factory.construct(tag)
            else:
                assert isinstance(factory.construct(tag), expected), tag


# 2 x 3 and non-symmetric, to notice a transposed or re-ordered matrix
JACOBIAN = np.array([[1.0, 2, 3], [4, 5, 6]])


class JacobianEdge(g2o.VariableVectorXEdge):
    def __init__(self, jacobian):
        super().__init__()
        self.input = jacobian
        self.seen = None
        self.set_dimension(2)
        self.resize(1)
        self.set_information(np.eye(2))

    def evaluate(self, with_jacobians):
        self.error = JACOBIAN @ self.vertex(0).estimate() - self.measurement()
        if with_jacobians:
            self.set_jacobian(0, self.input)
            self.seen = self.jacobian(0).copy()
        return True


class PointVertex(g2o.VectorXVertex):
    def __init__(self):
        super().__init__()
        self.set_dimension(3)

    def oplus_impl(self, update):
        self.set_estimate(self.estimate() + update)


def read_only(matrix):
    matrix = matrix.copy()
    matrix.flags.writeable = False
    return matrix


VARIANTS = [
    np.ascontiguousarray(JACOBIAN),
    np.asfortranarray(JACOBIAN),
    read_only(JACOBIAN),
    JACOBIAN.astype(np.int64),
    np.repeat(JACOBIAN, 2, axis=1)[:, ::2],  # neither C nor F contiguous
]


class TestJacobian:
    @staticmethod
    def linearize(jacobian):
        optimizer = g2o.SparseOptimizer()
        solver = g2o.BlockSolverX(g2o.LinearSolverEigenX())
        optimizer.set_algorithm(g2o.OptimizationAlgorithmLevenberg(solver))
        vertex = PointVertex()
        vertex.set_id(0)
        optimizer.add_vertex(vertex)
        edge = JacobianEdge(jacobian)
        edge.set_vertex(0, vertex)
        edge.set_measurement(np.array([1.0, 2.0]))
        optimizer.add_edge(edge)
        optimizer.initialize_optimization()
        optimizer.optimize(1)
        return edge

    @pytest.mark.parametrize("jacobian", VARIANTS)
    def test_variable_edge(self, jacobian):
        np.testing.assert_array_equal(self.linearize(jacobian).seen, JACOBIAN)

    def test_outside_linearize(self):
        edge = JacobianEdge(JACOBIAN)
        edge.set_vertex(0, PointVertex())
        edge.set_jacobian(0, JACOBIAN)
        np.testing.assert_array_equal(edge.jacobian(0), JACOBIAN)
        with pytest.raises(ValueError, match="2x3, got 3x2"):
            edge.set_jacobian(0, JACOBIAN.T)
        with pytest.raises(IndexError):
            edge.set_jacobian(1, JACOBIAN)

    @pytest.mark.parametrize("order", ["C", "F"])
    @pytest.mark.parametrize("use_property", [False, True])
    def test_binary_edge(self, order, use_property):
        xi = np.arange(9.0).reshape(3, 3)
        xj = xi + 10

        class Edge(g2o.EdgeSE2):
            def evaluate(self, with_jacobians):
                super().evaluate(False)
                if not with_jacobians:
                    return True
                if use_property:
                    self.jacobian_oplus_xi = np.array(xi, order=order)
                    self.jacobian_oplus_xj = read_only(np.array(xj, order=order))
                else:
                    self.set_jacobian(0, np.array(xi, order=order))
                    self.set_jacobian(1, read_only(np.array(xj, order=order)))
                self.seen = [self.jacobian(0), self.jacobian(1)]
                for bad in [np.eye(2), np.zeros((3, 4))]:
                    with pytest.raises(ValueError, match="3x3"):
                        self.set_jacobian(0, bad)
                    with pytest.raises(ValueError, match="3x3"):
                        self.jacobian_oplus_xj = bad
                return True

        optimizer = g2o.SparseOptimizer()
        solver = g2o.BlockSolverSE2(g2o.LinearSolverEigenSE2())
        optimizer.set_algorithm(g2o.OptimizationAlgorithmLevenberg(solver))
        for i in range(2):
            v = g2o.VertexSE2()
            v.set_id(i)
            v.set_fixed(i == 0)
            optimizer.add_vertex(v)
        edge = Edge()
        edge.set_vertex(0, optimizer.vertex(0))
        edge.set_vertex(1, optimizer.vertex(1))
        edge.set_measurement(g2o.SE2(1, 0, 0))
        edge.set_information(np.eye(3))
        optimizer.add_edge(edge)
        optimizer.initialize_optimization()
        optimizer.optimize(1)
        np.testing.assert_array_equal(edge.seen[0], xi)
        np.testing.assert_array_equal(edge.seen[1], xj)


class TestInformation:
    @pytest.mark.parametrize("order", ["C", "F"])
    def test_orders(self, order):
        info = np.array([[4, 1, 0], [2, 5, 0], [0, 3, 6]], order=order)
        edge = g2o.EdgeSE2()
        edge.set_information(info)
        np.testing.assert_array_equal(edge.information(), info)

    def test_wrong_shape(self):
        edge = g2o.EdgeSE2()
        for bad in [np.eye(2), np.zeros((3, 4))]:
            with pytest.raises(ValueError, match="3x3"):
                edge.set_information(bad)
