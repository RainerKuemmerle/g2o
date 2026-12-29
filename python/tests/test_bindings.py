"""Tests for the safety checks and features of the bindings."""

import gc

import g2opy as g2o
import numpy as np
import pytest

FORMATS = ["G2O", "JSON", "BINARY"]
ALGORITHMS = [
    "OptimizationAlgorithmGaussNewton",
    "OptimizationAlgorithmLevenberg",
    "OptimizationAlgorithmDogleg",
]


def make_optimizer(linear_solver="EigenSE2", algorithm=ALGORITHMS[0]):
    optimizer = g2o.SparseOptimizer()
    solver_type = getattr(g2o, "BlockSolver" + linear_solver[-3:])
    solver = solver_type(getattr(g2o, "LinearSolver" + linear_solver)())
    optimizer.set_algorithm(getattr(g2o, algorithm)(solver))
    return optimizer


def add_se2_chain(optimizer, num=3):
    """Poses at the origin, the first one is fixed."""
    for i in range(num):
        v = g2o.VertexSE2()
        v.set_id(i)
        v.set_fixed(i == 0)
        optimizer.add_vertex(v)
    for i in range(num - 1):
        e = g2o.EdgeSE2()
        e.set_vertex(0, optimizer.vertex(i))
        e.set_vertex(1, optimizer.vertex(i + 1))
        e.set_measurement(g2o.SE2(1, 0.5, 0.2))
        e.set_information(np.eye(3))
        optimizer.add_edge(e)


def estimates(optimizer, num=3):
    return [optimizer.vertex(i).estimate().to_vector() for i in range(num)]


class TestUpdate:
    def test_update(self):
        optimizer = make_optimizer()
        add_se2_chain(optimizer)
        optimizer.initialize_optimization()
        update = np.array([0.1, 0.2, 0.3, -0.4, 0.5, -0.6])
        optimizer.update(update)

        mapping = optimizer.index_mapping()
        assert sorted(v.id() for v in mapping) == [1, 2]
        for i, v in enumerate(mapping):
            np.testing.assert_allclose(
                v.estimate().to_vector(), update[3 * i : 3 * i + 3]
            )
        np.testing.assert_allclose(estimates(optimizer)[0], 0)

    @pytest.mark.parametrize("size", [0, 1, 5, 7])
    def test_wrong_size(self, size):
        optimizer = make_optimizer()
        add_se2_chain(optimizer)
        optimizer.initialize_optimization()
        with pytest.raises(ValueError, match="expected 6"):
            optimizer.update(np.ones(size))
        np.testing.assert_allclose(estimates(optimizer), 0)

    def test_scalar(self):
        optimizer = make_optimizer()
        with pytest.raises(TypeError):
            optimizer.update(1.0)


class TestOplusSize:
    """The size of the update has to match the dimension of the vertex."""

    @pytest.mark.parametrize("size", [0, 1, 2, 4])
    def test_wrong_size(self, size):
        v = g2o.VertexSE2()
        v.set_estimate(g2o.SE2(1, 2, 0))
        with pytest.raises(ValueError, match="expected 3"):
            v.oplus(np.zeros(size))
        assert np.array_equal(v.estimate().to_vector(), [1, 2, 0])

    def test_dynamic_vertex_defined_in_python(self):
        updates = []

        class Vertex(g2o.VectorXVertex):
            def oplus_impl(self, update):
                updates.append(np.array(update))

        v = Vertex()
        with pytest.raises(ValueError):
            v.oplus(np.zeros(2))  # no dimension yet
        v.set_dimension(2)
        with pytest.raises(ValueError, match="expected 2"):
            v.oplus(np.zeros(3))
        assert not updates
        v.oplus(np.array([1.0, 2.0]))
        assert np.array_equal(updates, [[1.0, 2.0]])

    def test_scam_oplus_impl(self):
        v = g2o.VertexSCam()
        with pytest.raises(ValueError, match="expected 6"):
            v.oplus_impl(np.zeros(3))

    @pytest.mark.parametrize("method", ["oplus", "oplus_impl"])
    def test_scam_transforms_follow_the_estimate(self, method):
        g2o.VertexSCam.set_cam(500, 500, 320, 240, 0.075)
        v = g2o.VertexSCam()
        v.set_estimate(g2o.Isometry3d(np.eye(3), np.array([0.0, 0.0, -1.0])))
        assert np.allclose(v.w2n[:, 3], [0, 0, 1])
        v.push()
        getattr(v, method)(np.array([0.5, 0, 0, 0, 0, 0]))
        assert np.allclose(v.w2n[:, 3], [-0.5, 0, 1])
        assert np.allclose(v.map_point(np.array([0.5, 0, 1.0]))[:2], [320, 240])
        v.pop()
        assert np.allclose(v.w2n[:, 3], [0, 0, 1])


class TestNotFiniteMarginals:
    @pytest.mark.parametrize("linear_solver", ["EigenSE2", "BlockCholeskySE2"])
    def test_failure(self, linear_solver):
        optimizer = make_optimizer(linear_solver)
        for i in range(2):
            v = g2o.VertexSE2()
            v.set_id(i)
            v.set_fixed(i == 0)
            optimizer.add_vertex(v)
        e = g2o.EdgeSE2()
        e.set_vertex(0, optimizer.vertex(0))
        e.set_vertex(1, optimizer.vertex(1))
        e.set_measurement(g2o.SE2(1, 0, 0))
        e.set_information(np.full((3, 3), np.nan))
        optimizer.add_edge(e)
        optimizer.initialize_optimization()
        optimizer.optimize(1)

        _, ok = optimizer.compute_marginals([(0, 0)])
        assert not ok


class TestSolverOwnership:
    @pytest.mark.parametrize(
        "kind", ["Eigen", "Dense", "PCG", "CSparse", "Cholmod", "BlockCholesky"]
    )
    def test_linear_solver_reuse(self, kind):
        if not hasattr(g2o, f"LinearSolver{kind}SE2"):
            pytest.skip(f"{kind} not available")
        linear_solver = getattr(g2o, f"LinearSolver{kind}SE2")()
        block_solver = g2o.BlockSolverSE2(linear_solver)
        with pytest.raises(ValueError, match="already passed to a block solver"):
            g2o.BlockSolverSE2(linear_solver)
        for name, args in [
            ("set_write_debug", (True,)),
            ("write_debug", ()),
            ("set_block_ordering", (True,)),
        ]:
            if hasattr(linear_solver, name):
                with pytest.raises(ValueError, match="already passed"):
                    getattr(linear_solver, name)(*args)
        g2o.OptimizationAlgorithmGaussNewton(block_solver)

    @pytest.mark.parametrize("second", ALGORITHMS)
    @pytest.mark.parametrize("first", ALGORITHMS)
    def test_block_solver_reuse(self, first, second):
        block_solver = g2o.BlockSolverSE2(g2o.LinearSolverEigenSE2())
        algorithm = getattr(g2o, first)(block_solver)
        with pytest.raises(ValueError, match="already passed to an optimization"):
            getattr(g2o, second)(block_solver)
        with pytest.raises(ValueError, match="already passed"):
            block_solver.write_debug()
        with pytest.raises(ValueError, match="already passed"):
            block_solver.set_write_debug(True)

        # the first algorithm is not affected
        optimizer = g2o.SparseOptimizer()
        optimizer.set_algorithm(algorithm)
        add_se2_chain(optimizer)
        optimizer.initialize_optimization()
        assert optimizer.optimize(10) > 0
        assert optimizer.active_chi2() < 1e-6


class TestSparseBlockMatrix:
    def test_out_of_range(self):
        optimizer = make_optimizer()
        add_se2_chain(optimizer)
        optimizer.initialize_optimization()
        optimizer.optimize(1)
        matrix, ok = optimizer.compute_marginals([(0, 0), (1, 1)])
        assert ok
        assert matrix.has_block(0, 0)
        assert not matrix.has_block(0, 1)
        assert matrix.block(0, 1) is None
        assert matrix.block(1, 1).shape == (3, 3)
        assert matrix.rows_of_block(1) == 3
        assert matrix.cols_of_block(1) == 3
        assert matrix.row_base_of_block(1) == 3
        assert matrix.col_base_of_block(1) == 3
        self.check_out_of_range(matrix, 2)

    def test_empty(self):
        self.check_out_of_range(g2o.SparseBlockMatrixX(), 0)

    @staticmethod
    def check_out_of_range(matrix, size):
        for i in [-1, size, 1000]:
            assert not matrix.has_block(i, 0)
            assert not matrix.has_block(0, i)
            with pytest.raises(IndexError):
                matrix.block(i, 0)
            with pytest.raises(IndexError):
                matrix.block(0, i)
            for name in ["rows_of", "cols_of", "row_base_of", "col_base_of"]:
                with pytest.raises(IndexError):
                    getattr(matrix, name + "_block")(i)


class TestFindActive:
    def test_find_active(self):
        optimizer = make_optimizer()
        add_se2_chain(optimizer)
        unused = g2o.VertexSE2()
        unused.set_id(10)
        optimizer.add_vertex(unused)
        inactive = g2o.EdgeSE2()
        inactive.set_vertex(0, optimizer.vertex(0))
        inactive.set_vertex(1, optimizer.vertex(2))
        inactive.set_level(1)
        optimizer.add_edge(inactive)
        optimizer.initialize_optimization()

        assert optimizer.find_active_vertex(optimizer.vertex(1)).id() == 1
        assert optimizer.find_active_vertex(unused) is None
        active = optimizer.active_edges()
        assert len(active) == 2
        for e in active:
            assert optimizer.find_active_edge(e) is e
        assert optimizer.find_active_edge(inactive) is None


class TestBlockCholesky:
    @pytest.mark.parametrize("group", ["SE2", "SE3"])
    def test_same_result_as_eigen(self, group):
        results = []
        for kind in ["Eigen", "BlockCholesky"]:
            optimizer = make_optimizer(kind + group)
            vertex_type = getattr(g2o, "Vertex" + group)
            for i in range(4):
                v = vertex_type()
                v.set_id(i)
                v.set_fixed(i == 0)
                optimizer.add_vertex(v)
            for i, j in [(0, 1), (1, 2), (2, 3), (3, 0), (1, 3)]:
                e = getattr(g2o, "Edge" + group)()
                e.set_vertex(0, optimizer.vertex(i))
                e.set_vertex(1, optimizer.vertex(j))
                if group == "SE2":
                    e.set_measurement(g2o.SE2(1, 0.1 * i, 0.3))
                    e.set_information(np.eye(3))
                else:
                    c, s = np.cos(0.3), np.sin(0.3)
                    pose = np.array(
                        [
                            [c, -s, 0, 1],
                            [s, c, 0, 0.1 * i],
                            [0, 0, 1, 0.2],
                            [0, 0, 0, 1],
                        ]
                    )
                    e.set_measurement(g2o.Isometry3d(pose))
                    e.set_information(np.eye(6))
                optimizer.add_edge(e)
            optimizer.initialize_optimization()
            assert optimizer.optimize(5) == 5
            optimizer.compute_active_errors()
            data = [optimizer.vertex(i).get_estimate_data() for i in range(4)]
            results.append((np.array(data), optimizer.active_chi2()))
        assert np.abs(results[0][0]).max() > 0.2
        np.testing.assert_allclose(results[0][0], results[1][0], atol=1e-8)
        assert results[0][1] == pytest.approx(results[1][1])

    def test_no_block_ordering(self):
        solver = g2o.LinearSolverBlockCholeskySim3()
        assert not hasattr(solver, "set_block_ordering")
        solver.set_write_debug(False)
        assert not solver.write_debug()
        assert not hasattr(g2o, "LinearSolverBlockCholeskyX")


class TestAlgorithms:
    def test_levenberg_settings(self):
        algorithm = g2o.OptimizationAlgorithmLevenberg(
            g2o.BlockSolverSE2(g2o.LinearSolverEigenSE2())
        )
        algorithm.set_max_trials_after_failure(7)
        assert algorithm.max_trials_after_failure() == 7
        algorithm.set_user_lambda_init(100.0)
        assert algorithm.user_lambda_init() == 100.0

        optimizer = g2o.SparseOptimizer()
        optimizer.set_algorithm(algorithm)
        add_se2_chain(optimizer)
        optimizer.initialize_optimization()
        optimizer.optimize(1)
        assert algorithm.levenberg_iteration() == 1
        # lambda is decreased after a successful step
        assert 100.0 / 3 - 1e-9 <= algorithm.current_lambda() < 100.0

    def test_dogleg_state(self):
        algorithm = g2o.OptimizationAlgorithmDogleg(
            g2o.BlockSolverSE2(g2o.LinearSolverEigenSE2())
        )
        step = g2o.OptimizationAlgorithmDogleg.Step
        assert algorithm.last_step() == step.UNDEFINED
        optimizer = g2o.SparseOptimizer()
        optimizer.set_algorithm(algorithm)
        add_se2_chain(optimizer)
        optimizer.initialize_optimization()
        optimizer.optimize(1)
        assert algorithm.last_step() in (step.SD, step.GN, step.DL)
        assert algorithm.trust_region() > 0


def make_abstract_graph():
    Graph = g2o.AbstractGraph
    graph = Graph()
    graph.fixed().append(0)
    parameter = Graph.AbstractParameter("PARAMS_SE2OFFSET", 5, [1, 2, 0.5])
    graph.parameters().append(parameter)
    for i in range(2):
        graph.vertices().append(Graph.AbstractVertex("VERTEX_SE2", i, [i, 0, 0.25]))
    graph.edges().append(
        Graph.AbstractEdge("EDGE_SE2", [0, 1], [1, 0, 0], [1, 0, 0, 2, 0, 3])
    )
    return graph


def as_tuple(graph):
    def data(element):
        return [(d.tag, d.data.strip()) for d in element.data]

    return (
        list(graph.fixed()),
        [(p.tag, p.id, list(p.value)) for p in graph.parameters()],
        [
            (v.tag, v.id, list(v.estimate), list(v.additional_values), data(v))
            for v in graph.vertices()
        ],
        [
            (
                e.tag,
                list(e.ids),
                list(e.param_ids),
                list(e.measurement),
                list(e.information),
                list(e.additional_values),
                e.level,
                data(e),
            )
            for e in graph.edges()
        ],
    )


class TestAbstractGraph:
    @pytest.mark.parametrize("fmt", FORMATS)
    def test_round_trip(self, tmp_path, fmt):
        graph = make_abstract_graph()
        graph.edges()[0].level = 2
        filename = tmp_path / "graph"
        assert graph.save(filename, getattr(g2o.IoFormat, fmt))

        loaded = g2o.AbstractGraph()
        vertices = loaded.vertices()
        assert loaded.load(str(filename), getattr(g2o.IoFormat, fmt))
        assert as_tuple(loaded) == as_tuple(graph)
        assert len(vertices) == 2  # the same list as before loading

    @pytest.mark.parametrize("fmt", ["JSON", "BINARY"])
    def test_round_trip_data(self, tmp_path, fmt):
        graph = make_abstract_graph()
        vertex = graph.vertices()[0]
        vertex.data.append(g2o.AbstractGraph.AbstractData("TAG", "some text"))
        vertex.additional_values = np.array([4.0, 5.0])
        assert graph.save(tmp_path / "graph", getattr(g2o.IoFormat, fmt))
        loaded = g2o.AbstractGraph()
        assert loaded.load(tmp_path / "graph", getattr(g2o.IoFormat, fmt))
        assert as_tuple(loaded) == as_tuple(graph)

    def test_editing(self):
        graph = make_abstract_graph()
        vertex = graph.vertices()[0]
        vertex.estimate[0] = 42
        vertex.estimate.append(1)
        graph.edges()[0].ids[1] = 7
        graph.parameters()[0].value = (3, 4, 5)
        # references remain valid while the lists grow
        for i in range(1000):
            graph.vertices().append(g2o.AbstractGraph.AbstractVertex("V", i))
        gc.collect()
        vertex.tag = "CHANGED"
        first = graph.vertices()[0]
        assert (first.tag, list(first.estimate)) == ("CHANGED", [42, 0, 0.25, 1])
        assert list(graph.edges()[0].ids) == [0, 7]
        assert list(graph.parameters()[0].value) == [3, 4, 5]
        del graph
        gc.collect()
        assert vertex.tag == "CHANGED"

    def test_clear(self):
        graph = make_abstract_graph()
        edges = graph.edges()
        graph.clear()
        assert as_tuple(graph) == ([], [], [], [])
        assert len(edges) == 0

    def test_rename_tags(self):
        graph = make_abstract_graph()
        data = g2o.AbstractGraph.AbstractData("A", "x")
        graph.vertices()[0].data.append(data)
        graph.edges()[0].data.append(data)  # shared, renamed only once
        vertex = graph.vertices()[1]
        graph.rename_tags(
            {"VERTEX_SE2": "V", "PARAMS_SE2OFFSET": "P", "A": "B", "B": "C"}
        )
        assert vertex.tag == "V"
        assert graph.parameters()[0].tag == "P"
        assert graph.edges()[0].tag == "EDGE_SE2"
        assert data.tag == "B"

    def test_invalid_entry(self, tmp_path):
        filename = tmp_path / "graph.g2o"
        filename.write_text("keep")
        graph = make_abstract_graph()
        graph.vertices()[0].estimate.append("a")
        with pytest.raises(TypeError, match="estimate"):
            graph.save(filename)
        graph = make_abstract_graph()
        graph.edges().append(None)
        with pytest.raises(TypeError, match="edges"):
            graph.save(filename)
        assert filename.read_text() == "keep"

    def test_file_errors(self, tmp_path):
        graph = make_abstract_graph()
        assert not graph.save(tmp_path / "missing" / "graph.g2o")
        assert not graph.load(tmp_path / "missing.g2o")
        (tmp_path / "broken.json").write_text("{")
        assert not graph.load(tmp_path / "broken.json", g2o.IoFormat.JSON)
        assert as_tuple(graph) == as_tuple(make_abstract_graph())

    @pytest.mark.parametrize("fmt", FORMATS)
    def test_load_saved_optimizer(self, tmp_path, fmt):
        optimizer = make_optimizer()
        add_se2_chain(optimizer)
        optimizer.vertex(1).set_estimate(g2o.SE2(1, 2, 0.5))
        assert optimizer.save(tmp_path / "graph", getattr(g2o.IoFormat, fmt))
        reloaded = make_optimizer()
        assert reloaded.load(tmp_path / "graph", getattr(g2o.IoFormat, fmt))
        np.testing.assert_allclose(estimates(reloaded), estimates(optimizer))
        graph = g2o.AbstractGraph()
        assert graph.load(tmp_path / "graph", getattr(g2o.IoFormat, fmt))
        assert list(graph.fixed()) == [0]
        assert [v.id for v in graph.vertices()] == [0, 1, 2]
        np.testing.assert_allclose(list(graph.vertices()[1].estimate), [1, 2, 0.5])
        edge = graph.edges()[0]
        assert (edge.tag, list(edge.ids)) == ("EDGE_SE2", [0, 1])
        np.testing.assert_allclose(list(edge.measurement), [1, 0.5, 0.2])
        assert list(edge.information) == [1, 0, 0, 1, 0, 1]

    @pytest.mark.parametrize("fmt", FORMATS)
    def test_save_subset(self, tmp_path, fmt):
        io_format = getattr(g2o.IoFormat, fmt)
        optimizer = make_optimizer()
        add_se2_chain(optimizer)
        graph = g2o.AbstractGraph()

        vertices = {optimizer.vertex(0), optimizer.vertex(1)}
        assert optimizer.save_subset(tmp_path / "v", vertices, io_format)
        assert graph.load(tmp_path / "v", io_format)
        assert sorted(v.id for v in graph.vertices()) == [0, 1]
        assert [list(e.ids) for e in graph.edges()] == [[0, 1]]

        edge = next(e for e in optimizer.edges() if e.vertex(0).id() == 1)
        assert optimizer.save_subset(tmp_path / "e", eset={edge}, format=io_format)
        assert graph.load(tmp_path / "e", io_format)
        assert sorted(v.id for v in graph.vertices()) == [1, 2]
        assert [list(e.ids) for e in graph.edges()] == [[1, 2]]
