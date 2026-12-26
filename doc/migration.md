# Migrating to g2o 3.0

This guide covers the changes since the last release from the `master` branch (`20241228_git`).
Changes which also affect users of g2opy 2.3.0 or the former `pymem` branch are listed in the [changelog](../CHANGELOG.md).

## Files saved by an older version

**Check your `.g2o` files before relying on them.** The text format is line based as before and most types are unchanged.
The following types differ, and none of these cases is guaranteed to report an error.

| Tag | Change |
| --- | --- |
| `VERTEX_SE3:EXPMAP`, `EDGE_SE3:EXPMAP` | The pose used to be stored as its inverse. It is now stored as it is, so old files load with **inverted poses**. Invert the estimate or the measurement after loading an old file. |
| `VERTEX_CAM` | The camera matrix and the baseline are neither loaded nor saved. Call `setKcam()` after loading. |
| `EDGE_SE3_PROJECT_XYZ:EXPMAP`, `EDGE_SE3_PROJECT_XYZONLYPOSE:EXPMAP`, `EDGE_STEREO_SE3_PROJECT_XYZ:EXPMAP`, `EDGE_STEREO_SE3_PROJECT_XYZONLYPOSE:EXPMAP` | The camera parameters (`fx`, `fy`, `cx`, `cy`, `bf`) and the point `Xw` are neither loaded nor saved. Set them after loading. |
| `VERTEX_SIM3:EXPMAP`, `EDGE_SIM3:EXPMAP` | Stored as quaternion, translation, and scale instead of the logarithm of the inverse. The focal lengths, principal points and the flag for a fixed scale of the vertex are not stored. Old files cannot be used. |
| `VERTEX_PLANE`, `EDGE_SE3_PLANE_CALIB` | The color is no longer stored. For the edge it preceded the information matrix, so the information matrix of an old file is read incorrectly. |
| `EDGE_SE2_SEGMENT2D_POINTLINE` | The number of the point is no longer stored. It preceded the measurement, so old files are read incorrectly. |
| `VERTEX_LINE2D` | The IDs of the end points are no longer stored. |
| `EDGE_SE2_LOTSOFXY`, `EDGE_SE3_LOTSOF_XYZ` | The number of elements is stored differently. Old files cannot be used. |
| `VERTEX3`, `EDGE3`, `PARAMS_STEREOCAMERACALIB` | Not available anymore. |

In addition to the text format, graphs can be stored as JSON or in a binary format, see [file-format.md](file-format.md):

```cpp
optimizer.save("graph.json", g2o::io::Format::kJson);
optimizer.load("graph.json", g2o::io::Format::kJson);
```

Note that the format is the second argument of `save()`, which was the level before. Use `save(filename, g2o::io::Format::kG2O, level)`.

## Ownership

The graph shares the ownership of its elements. Do not `delete` anything passed to g2o.

```cpp
// before
auto* v = new g2o::VertexSE2();
v->setId(0);
optimizer.addVertex(v);
auto* w = static_cast<g2o::VertexSE2*>(optimizer.vertex(0));

// now
auto v = std::make_shared<g2o::VertexSE2>();
v->setId(0);
optimizer.addVertex(v);
auto w = std::static_pointer_cast<g2o::VertexSE2>(optimizer.vertex(0));
```

The same applies to `addEdge()`, `addParameter()`, `setRobustKernel()`, `setAlgorithm()`, `Edge::vertices()`, and the graph actions.

Vertices do not store the edges connected to them. Use the look-up provided by the graph, which has to be created again if the graph changes:

```cpp
// before
for (g2o::HyperGraph::Edge* e : v->edges()) { /* ... */ }

// now
const auto lookup = optimizer.createVertexEdgeLookup();
const auto [it, found] = lookup.lookup(v->id());
if (found) {
  for (const auto& e : it->second) { /* ... */ }
}
```

Graphs cannot be copied. Use `addGraph()` to add the elements of another graph.

## Algorithms and solvers

```cpp
// before
auto* algorithm = new g2o::OptimizationAlgorithmLevenberg(
    std::make_unique<BlockSolver>(std::make_unique<LinearSolver>()));
optimizer.setAlgorithm(algorithm);

// now
optimizer.setAlgorithm(std::make_shared<g2o::OptimizationAlgorithmLevenberg>(
    std::make_unique<BlockSolver>(std::make_unique<LinearSolver>())));
```

All the algorithms take a `std::unique_ptr<g2o::Solver>`. `OptimizationAlgorithmDogleg` throws `std::invalid_argument` if this is not a block solver.

The factories return a reference. `destroy()` has been removed, the instances are released at the end of the program.

```cpp
// before
g2o::OptimizationAlgorithmFactory::instance()->construct("lm_var", property);
// now
g2o::OptimizationAlgorithmFactory::instance().construct("lm_var", property);
```

This applies to `Factory`, `RobustKernelFactory`, `OptimizationAlgorithmFactory` and `HyperGraphActionLibrary`.

The flag for stopping the optimization is atomic, since it typically is set by another thread:

```cpp
std::atomic<bool> stop = false;  // before: bool
optimizer.setForceStopFlag(&stop);
```

## Own vertices and edges

```cpp
// before
class VertexCircle : public g2o::BaseVertex<3, Eigen::Vector3d> {
 public:
  bool read(std::istream& is) override;
  bool write(std::ostream& os) const override;
  void setToOriginImpl() override { _estimate.setZero(); }
  void oplusImpl(const double* update) override {
    _estimate += Eigen::Vector3d::ConstMapType(update);
  }
};

// now
class VertexCircle : public g2o::BaseVertex<VertexCircle, 3, Eigen::Vector3d> {
 public:
  void oplusImpl(const g2o::VectorX::MapType& update) {
    estimate_ += update.head<kDimension>();
  }
};
```

- `BaseVertex` takes the derived class as its first template argument.
- `oplusImpl()` receives an Eigen map and is not virtual.
- `setToOriginImpl()` is no longer needed.
- `read()` and `write()` have been removed. Loading and saving is based on the vector returned by `g2o::TypeTraits`. Specialize it, if you use your own type for an estimate, a measurement, or a parameter.
- Members are named `estimate_`, `measurement_`, `information_`, and `error_` instead of having a leading underscore.

## IDs

The IDs of vertices and parameters are 64 bit integers, `g2o::HyperGraph::IdType`. Replace `int` by this type or `auto` to avoid truncating an ID. The index of a vertex in the Hessian is still an `int`.

## Traversing the graph

`HyperDijkstra`, `EstimatePropagator` and the cost functions `EstimatePropagatorCost` and `EstimatePropagatorCostOdometry` take a reference to the graph:

```cpp
// before
g2o::HyperDijkstra dijkstra(&optimizer);
// now
g2o::HyperDijkstra dijkstra(optimizer);
```

## Sparse block matrices

A `SparseBlockMatrix` can be moved, but not copied. Copying it lead to freeing the memory twice.

| Before | Now |
| --- | --- |
| `auto b = a;` | `auto b = a.clone();`, a `std::unique_ptr` |
| `a.multiply(dest, b)` with `dest` being a null pointer | `auto dest = a.multiply(b);` |
| `a.symmPermutation(dest, pinv)` with `dest` being a null pointer | `auto dest = a.symmPermutation(pinv);` |
| `a.slice(...)` | removed |

`multiply()` and `symmPermutation()` accept a reference to an existing matrix to re-use its memory.

## Files and libraries

- The `.hpp` files have been merged into the header with the same name, e.g., `g2o/core/block_solver.h`.
- `g2o/core/ownership.h`, `g2o/core/io_helper.h`, `g2o/stuff/command_args.h` and `g2o/stuff/color_macros.h` have been removed. The programs of g2o use [CLI11](https://github.com/CLIUtils/CLI11) to parse the command line.
- The simulator is a library, see `g2o/simulator`.
- The example `g2o_hierarchical` has been removed.
- The Python bindings are part of this repository, see [python/README.md](../python/README.md).

## Releases

Releases are tagged with their version, e.g., `v3.0.0`, instead of the date (`20241228_git`).
The libraries, the CMake package and g2opy share the same version.
