# g2opy - Python Bindings for g2o

This is a Python binding of [g2o](https://github.com/RainerKuemmerle/g2o), a C++ library for graph-based optimization.

## Features

g2opy provides high-level Python bindings for most common g2o use cases:

- **Optimization Algorithms**: Gauss-Newton, Levenberg-Marquardt, Dogleg
- **Linear Solvers**: Dense, Eigen, PCG, CSparse, CHOLMOD
- **SLAM Types**:
  - **2D SLAM**: SE2 poses, XY points, pose-to-pose/point constraints
  - **3D SLAM**: SE3 poses, XYZ points, pose-to-pose/point constraints
  - **SLAM Priors**: Pose priors, point priors, offset constraints
- **Bundle Adjustment (SBA)**: Multiple camera models and projection edges
- **SIM3 Optimization**: Similarity transforms with scale
- **ICP**: Generalized Iterative Closest Point (GICP)
- **Sensor Calibration**: SCLAM2D and multi-sensor calibration

## Usage

### Basic Optimization Example

```python
import g2opy
import numpy as np

# Create optimizer
optimizer = g2opy.SparseOptimizer()
solver = g2opy.BlockSolverSE2(g2opy.LinearSolverEigenSE2())
algorithm = g2opy.OptimizationAlgorithmLevenberg(solver)
optimizer.set_algorithm(algorithm)

# Add vertices and edges
v0 = g2opy.VertexSE2()
v0.set_id(0)
v0.set_estimate(g2opy.SE2(0, 0, 0))
v0.set_fixed(True)
optimizer.add_vertex(v0)

v1 = g2opy.VertexSE2()
v1.set_id(1)
optimizer.add_vertex(v1)

edge = g2opy.EdgeSE2()
edge.set_vertex(0, v0)
edge.set_vertex(1, v1)
edge.set_measurement(g2opy.SE2(1, 0, 0))
edge.set_information(np.eye(3))
optimizer.add_edge(edge)

# Optimize
optimizer.initialize_optimization()
optimizer.optimize(10)
```

A block solver takes ownership of the linear solver and an optimization
algorithm takes ownership of the block solver. Neither can be used a second
time.

`optimizer.update(x)` applies an increment to the estimates. `x` is an array
whose entries are ordered as the vertices of `optimizer.index_mapping()`, each
having `dimension()` entries.

### Creating Types by Factory

You can dynamically create vertices and edges using the Factory pattern:

```python
import g2opy

factory = g2opy.Factory.instance()

# List all available types
all_types = factory.known_types()
print("Available types:", all_types)

# Create edge by type name, None for an unknown name
edge = factory.construct("EDGE_SE2")  # Creates EdgeSE2
```

You can also obtain information about a type:

```python
import g2opy

factory = g2opy.Factory.instance()
info = factory.type_info("EDGE_SE2")
print(f"Dimension: {info.dimension}")
print(f"Number of vertices: {info.number_vertices}")
```

### User-Defined Types

For dynamic optimization variables, derive from `VectorXVertex` and
`VariableVectorXEdge`:

```python
import g2opy
import numpy as np


class PointVertex(g2opy.VectorXVertex):
    def __init__(self) -> None:
        super().__init__()
        self.set_dimension(3)

    def oplus_impl(self, update) -> None:
        self.set_estimate(self.estimate() + update)


class PriorEdge(g2opy.VariableVectorXEdge):
    def __init__(self) -> None:
        super().__init__()
        self.set_dimension(3)  # dimension of the error function
        self.resize(1)  # number of vertices
        self.set_information(np.eye(3))

    # writes the error and, if requested, the Jacobians. Return False to have
    # the Jacobians computed numerically.
    def evaluate(self, with_jacobians: bool) -> bool:
        self.error = self.vertex(0).estimate() - self.measurement()
        if with_jacobians:
            self.set_jacobian(0, np.eye(3))
        return True


def main() -> None:
    optimizer = g2opy.SparseOptimizer()
    solver = g2opy.BlockSolverX(g2opy.LinearSolverEigenX())
    optimizer.set_algorithm(g2opy.OptimizationAlgorithmGaussNewton(solver))

    vertex = PointVertex()
    vertex.set_id(0)
    optimizer.add_vertex(vertex)

    edge = PriorEdge()
    edge.set_vertex(0, vertex)
    edge.set_measurement(np.array([1.5, 2.5, 3.5]))
    optimizer.add_edge(edge)

    optimizer.initialize_optimization()
    optimizer.optimize(1)
    print(vertex.estimate())  # [1.5 2.5 3.5]


main()
```

### Jacobians

An edge written in Python implements `evaluate(self, with_jacobians) -> bool`.
It always sets `error`. With `with_jacobians`, it writes the Jacobians with
`set_jacobian(i, matrix)` or by assigning to `jacobian_oplus_xi` and
`jacobian_oplus_xj` and returns `True`, or it returns `False` to have them
computed numerically. `compute_error()` calls `evaluate(False)`. A class derived
from a type of g2o may call `super().evaluate(with_jacobians)`.

`compute_jacobians()` computes the Jacobians of a single edge outside of an
optimization, `compute_numeric_jacobians()` always does so numerically, e.g., to
check the ones of an edge. Read them with `jacobian(i)`, which is empty before
and after an optimization. Reading `jacobian_oplus_xi` and `jacobian_oplus_xj`
returns a read-only copy.

```python
import g2opy

optimizer = g2opy.SparseOptimizer()
edge = g2opy.EdgeSE2()
for i in range(2):
    vertex = g2opy.VertexSE2()
    vertex.set_id(i)
    optimizer.add_vertex(vertex)
    edge.set_vertex(i, vertex)
edge.compute_jacobians()
print(edge.jacobian(0))
```

### Saving and Loading

`load()` and `save()` of the optimizer accept a filename and an `IoFormat`
(`G2O`, `JSON`, or `BINARY`). `save_subset()` writes only a set of vertices or
edges.

`AbstractGraph` gives access to the content of such a file without creating
vertices and edges, e.g., to convert or to modify it:

```python
import g2opy

graph = g2opy.AbstractGraph()
graph.vertices().append(g2opy.AbstractGraph.AbstractVertex("VERTEX_SE2", 0, [0, 0, 0]))
graph.fixed().append(0)
graph.vertices()[0].estimate[0] = 1.0
graph.rename_tags({"VERTEX_SE2": "VERTEX_XY"})
graph.rename_tags({"VERTEX_XY": "VERTEX_SE2"})

graph.save("graph.json", g2opy.IoFormat.JSON)
graph.load("graph.json", g2opy.IoFormat.JSON)
```

`fixed()`, `parameters()`, `vertices()`, and `edges()` return the lists held by
the graph, and the sequences of the elements (e.g., `estimate`, `ids`, `data`)
are plain lists as well. Assigning to such an attribute copies the values. The
content is converted to C++ by `save()` and `rename_tags()`, which raise a
`TypeError` for entries of a wrong type.

## Core Classes

### Optimizer

- `SparseOptimizer`: Main optimization framework
- `OptimizationAlgorithm`: Base class for optimization algorithms
  - `OptimizationAlgorithmGaussNewton`
  - `OptimizationAlgorithmLevenberg`
  - `OptimizationAlgorithmDogleg`

### Solvers

The names consist of the kind of solver and the block size, i.e., `SE2` (3x2),
`SE3` (6x3), `Sim3` (7x3), or `X` (dynamic).

- Block solvers: `BlockSolverSE2`, `BlockSolverSE3`, `BlockSolverSim3`,
  `BlockSolverX`
- Linear solvers, shown for `SE2`:
  - `LinearSolverDenseSE2`, `LinearSolverEigenSE2`, `LinearSolverPCGSE2`
  - `LinearSolverBlockCholeskySE2` (not available for `X`)
  - `LinearSolverCSparseSE2`, `LinearSolverCholmodSE2` (if g2o was built with
    CSparse or CHOLMOD)

### Graph Elements

- `HyperGraph`: Graph structure
- `OptimizableGraph`: Base graph with vertices and edges
- `AbstractGraph`: The data of a graph as stored in a file

### Eigen Types

- `Quaternion`: Double-precision quaternion, constructed from `(w, x, y, z)`
  or from an array of the coefficients `[x, y, z, w]`
- `Isometry2d`, `Isometry3d`: Rigid transformations
- `Rotation2d`: 2D rotation
- `AngleAxis`: Angle-axis representation
- `SE2`, `SE3Quat`: Special Euclidean groups

### Factory

- `Factory`: Dynamic type creation and registration
  - `construct(tag)`: Create vertex/edge by registered name
  - `known_types()`: List all registered types
  - `type_info(tag)`: Get dimension and structure information

### Parameters

- `Parameter`: Global optimization parameters
- `ParameterContainer`: Parameter storage
- Support for calibration parameters (camera intrinsics, SE2/SE3 offsets)

## Type Groups

Types are organized by category:

- **SLAM 2D**: `VertexSE2`, `VertexPointXY`, `EdgeSE2`, `EdgeSE2PointXY`, etc.
- **SLAM 3D**: `VertexSE3`, `VertexPointXYZ`, `EdgeSE3`, `EdgeSE3PointXYZ`, etc.
- **Bundle Adjustment**: `VertexCam`, `EdgeProjectXYZ2UV`,
  `EdgeStereoSE3ProjectXYZ`, etc.
- **SIM3**: `VertexSim3Expmap`, `EdgeSim3`, `EdgeSim3ProjectXYZ`
- **ICP**: `EdgeGICP`, `EdgeVVGicp`
- **SCLAM2D**: `VertexOdomDifferentialParams`, `EdgeSE2SensorCalib`

## Requirements & Building

Requirements:

- Python 3.11+
- Eigen3
- nanobind (included via CMake FetchContent)
- g2o (from this repository)

## Building

The Python bindings are built as part of the main g2o CMake build:

```bash
cd g2o/build
cmake .. -DG2O_BUILD_PYTHON=ON
cmake --build . --target g2opy
```

The compiled module will be in `build/lib/g2opy.*.so`. Alternatively,
`pip install .` in the root folder of g2o builds and installs the package.

## Performance Notes

### Threading

g2o operations that can take significant time release the Python GIL:
- `optimizer.optimize()` - Main optimization loop
- `optimizer.initialize_optimization()` - Graph initialization
- `optimizer.compute_marginals()` - Covariance computation
- `optimizer.compute_active_errors()` - Error evaluation

This allows other Python threads to run while optimization is in progress.

### Memory Management

The binding uses modern C++ memory management:
- Smart pointers for ownership clarity
- Automatic cleanup of resources
- Minimal copying of Eigen matrices

### Type Registration

All g2o types are automatically registered when the module loads.
The `Factory` class provides access to this registry for dynamic creation.

## References

- [Examples](examples)
- [g2o Repository](https://github.com/RainerKuemmerle/g2o)
- [g2o Paper](http://ais.informatik.uni-freiburg.de/publications/papers/kuemmerle11icra.pdf)
- [nanobind Documentation](https://nanobind.readthedocs.io/)

## Contributing

Improvements and bug reports are welcome! Please report issues to the
[g2o project](https://github.com/RainerKuemmerle/g2o).

## License

The binding code and Python examples are licensed under the BSD License.
The g2o library itself is licensed under BSD and LGPL (see main repository).

## Acknowledgments

The binding code is originally based on [g2opy](https://github.com/uoip/g2opy.git) by qihang@outlook.com.
