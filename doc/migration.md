# Migrating to g2o 3.0

This guide covers the changes since the last release from the `master` branch (`20241228_git`).
The main change is that raw pointers have been replaced by smart pointers, see [below](#smart-pointers).
Changes which also affect users of g2opy 2.3.0 or the former `pymem` branch are listed in the [changelog](../CHANGELOG.md).

## Files saved by an older version

**Check your `.g2o` files before relying on them.** The text format is line based as before and most types are unchanged.
The following types differ, and none of these cases is guaranteed to report an error.

| Tag | Change |
| --- | --- |
| `VERTEX_SE3:EXPMAP`, `EDGE_SE3:EXPMAP` | The pose used to be stored as its inverse. It is now stored as it is, so old files load with **inverted poses**. Invert the estimate or the measurement after loading an old file. |
| `VERTEX_SIM3:EXPMAP`, `EDGE_SIM3:EXPMAP` | Stored as quaternion, translation, and scale instead of the logarithm of the inverse. Old files cannot be used. |
| `VERTEX_PLANE`, `EDGE_SE3_PLANE_CALIB` | The color is no longer stored. For the edge it preceded the information matrix, so the information matrix of an old file is read incorrectly. |
| `EDGE_SE2_SEGMENT2D_POINTLINE` | The number of the point is no longer stored. It preceded the measurement, so old files are read incorrectly. |
| `VERTEX_LINE2D` | The IDs of the end points are no longer stored. |
| `EDGE_SE2_LOTSOFXY`, `EDGE_SE3_LOTSOF_XYZ` | The number of elements is stored differently. Old files cannot be used. |
| `VERTEX3`, `EDGE3`, `PARAMS_STEREOCAMERACALIB` | Not available anymore. |

The parameters of the camera of `VERTEX_CAM` and `EDGE_SE3_PROJECT_XYZ:EXPMAP`, including the stereo and `ONLYPOSE` variants, are loaded from old files. They are missing in files written by version 2.3.0, which load with the default parameters.

In addition to the text format, graphs can be stored as JSON or in a binary format, see [file-format.md](file-format.md):

```cpp
optimizer.save("graph.json", g2o::io::Format::kJson);
optimizer.load("graph.json", g2o::io::Format::kJson);
```

Note that the format is the second argument of `save()`, which was the level before. Use `save(filename, g2o::io::Format::kG2O, level)`.

## Smart pointers

On the `master` branch, elements were allocated by `new`, passed as raw pointers, and deleted by the graph. Now the graph and your code share the ownership by `std::shared_ptr`. Create the elements by `std::make_shared` and never `delete` anything passed to g2o.

```cpp
// before
auto* v = new g2o::VertexSE2();
v->setId(0);
optimizer.addVertex(v);

auto* e = new g2o::EdgeSE2();
e->setVertex(0, optimizer.vertex(0));
e->setVertex(1, optimizer.vertex(1));
e->setRobustKernel(new g2o::RobustKernelHuber());
optimizer.addEdge(e);

auto* w = static_cast<g2o::VertexSE2*>(optimizer.vertex(0));

// now
auto v = std::make_shared<g2o::VertexSE2>();
v->setId(0);
optimizer.addVertex(v);

auto e = std::make_shared<g2o::EdgeSE2>();
e->setVertex(0, optimizer.vertex(0));
e->setVertex(1, optimizer.vertex(1));
e->setRobustKernel(std::make_shared<g2o::RobustKernelHuber>());
optimizer.addEdge(e);

auto w = std::static_pointer_cast<g2o::VertexSE2>(optimizer.vertex(0));
```

### Overview

| Function | Before | Now |
| --- | --- | --- |
| `addVertex()`, `addEdge()`, `removeVertex()`, `removeEdge()`, `setEdgeVertex()`, `changeId()` | raw pointer | `std::shared_ptr` |
| `graph.vertex(id)`, `edge.vertex(i)`, `edge.vertices()`, `findGauge()` | raw pointer | `std::shared_ptr` |
| `graph.vertices()`, `graph.edges()`, `activeVertices()`, `activeEdges()` | containers of raw pointers | containers of `std::shared_ptr` |
| `indexMapping()` | container of raw pointers | unchanged |
| `addParameter()`, `parameter()` | raw pointer | `std::shared_ptr` |
| `setRobustKernel()`, `robustKernel()` | raw pointer | `std::shared_ptr` |
| `setAlgorithm()`, `algorithm()`, `solver()` | raw pointer | `std::shared_ptr`, a `std::unique_ptr` can be moved into `setAlgorithm()` |
| `addPreIterationAction()`, `addPostIterationAction()`, `addComputeErrorAction()` | raw pointer | `std::shared_ptr` |
| `setUserData()`, `addUserData()` | raw pointer | `std::shared_ptr` |
| `Factory::construct()` | raw pointer | `std::unique_ptr` |
| `RobustKernelFactory::construct()`, `createVertex()` of an edge | raw pointer | `std::shared_ptr` |

`EdgeSet` and `VertexSet` are a `std::unordered_set` of shared pointers instead of a `std::set`. Do not rely on the order of the elements.

### Casting

Replace `static_cast` and `dynamic_cast` by `std::static_pointer_cast` and `std::dynamic_pointer_cast`. Use `get()` for a raw pointer which does not own the element, e.g., within a loop:

```cpp
// before
for (const auto& id_vertex : optimizer.vertices()) {
  auto* v = static_cast<g2o::VertexSE2*>(id_vertex.second);
}

// now
for (const auto& id_vertex : optimizer.vertices()) {
  auto* v = static_cast<g2o::VertexSE2*>(id_vertex.second.get());
}
```

### Pitfalls

- Never create a `std::shared_ptr` from a raw pointer which is already owned by another one, e.g., `std::shared_ptr<g2o::VertexSE2>(ptr)` with `ptr` obtained by `get()`. This deletes the element twice.
- Elements on the stack or as a member by value cannot be added to a graph. The option `G2O_NO_IMPLICIT_OWNERSHIP_OF_OBJECTS`, which let the caller manage the memory, has been removed. Keep a `std::shared_ptr` instead.
- An element removed from the graph, or remaining after `clear()`, is released once the last `std::shared_ptr` to it is gone. An edge keeps its vertices alive, and a look-up of the edges, see below, keeps the edges alive.
- A robust kernel can be shared by several edges. Changing its width by `setDelta()` then affects all of them.
- Use an algorithm for a single optimizer only. It refers to the optimizer to which it was passed last.

### Looking up the edges of a vertex

Vertices do not store the edges connected to them, i.e., `Vertex::edges()` has been removed. Use the look-up provided by the graph, which has to be created again if the graph changes:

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

Creating the look-up visits all the edges. Create it once before a loop and not for each vertex. For the same reason, `removeVertex()` visits all the edges of the graph, use `removeVertices()` to remove several vertices.

### User data

The user data of a vertex or an edge is a vector instead of a linked list:

```cpp
// before
for (auto* d = v->userData(); d; d = d->next()) { /* ... */ }
// now
for (const auto& d : v->userData()) { /* ... */ }
```

### Copying a graph

Graphs cannot be copied. Use `addGraph()` to move the elements of another graph, which is empty afterwards. It returns `false` without changing anything if a vertex or parameter ID is already used.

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

The batch statistics have one entry per iteration which was run, `batchStatistics()` can be shorter than the number of iterations passed to `optimize()`. Times and iteration counts are the sums over an iteration. `G2OBatchStatistics::globalStats()` is `nullptr` after `optimize()` computing them.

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

- `BaseVertex` and `BaseDynamicVertex` take the derived class as their first template argument.
- `oplusImpl()` receives an Eigen map and is not virtual. It has to be accessible by the base class, i.e., public.
- A class deriving from a concrete vertex, e.g., from `VertexSE3`, cannot redefine `oplusImpl()`, it is never called and the compiler does not warn without `override`. To refresh values computed from the estimate, override `updateCacheImpl()` of `VertexSE2` or `VertexSE3`, which is virtual and which `oplus()`, `pop()` and `setEstimate()` call. To change the update itself, derive from `BaseVertex` instead.
- `VertexSCam` derives from `BaseVertex` instead of `VertexSE3`. Edges expecting a `VertexSE3`, e.g., `EdgeSE3` or `EdgeVVGicp`, cannot connect it anymore, this is not checked. Use `EdgeVVGicpSCam` for GICP between two cameras.
- `setToOriginImpl()` and `setToOrigin()` have been removed. Initialize the estimate in the constructor, if required.
- `read()` and `write()` have been removed. Loading and saving is based on the vector returned by `g2o::TypeTraits`. Specialize it, if you use your own type for an estimate, a measurement, or a parameter. Override `additionalValues()` and `setAdditionalValues()` to store further values, e.g., the parameters of a camera.
- The functions converting an estimate or a measurement to a vector, e.g., `setEstimateDataImpl()`, `getEstimateData()` or `measurementDimension()`, are implemented by the base class using `g2o::TypeTraits`. Remove your own implementation.
- Members have a trailing instead of a leading underscore, e.g., `estimate_`, `measurement_`, `information_`, `error_`, `vertices_`, and `jacobianOplusXi_`.
- The constant `Dimension` is named `kDimension`.
- `EIGEN_MAKE_ALIGNED_OPERATOR_NEW` is not required, since g2o uses C++17.

Within an edge, `vertexXnRaw<N>()` returns the raw pointer to a vertex. `vertexXn<N>()` returns a `std::shared_ptr`. Prefer the former for computing the error and the Jacobian, since it does not modify the reference count:

```cpp
// before
class EdgePointOnCircle
    : public g2o::BaseUnaryEdge<1, Eigen::Vector2d, VertexCircle> {
 public:
  bool read(std::istream& is) override;
  bool write(std::ostream& os) const override;
  void computeError() override {
    const auto* circle = static_cast<const VertexCircle*>(vertex(0));
    _error[0] = (_measurement - circle->estimate().head<2>()).norm() -
                circle->estimate()(2);
  }
};

// now
class EdgePointOnCircle
    : public g2o::BaseUnaryEdge<1, Eigen::Vector2d, VertexCircle> {
 public:
  bool evaluate(bool /*withJacobians*/) override {
    const VertexCircle* circle = vertexXnRaw<0>();
    error_[0] = (measurement_ - circle->estimate().head<2>()).norm() -
                circle->estimate()(2);
    return false;  // numeric Jacobians
  }
};
```

### Evaluating an edge

An edge implements one function, `bool evaluate(bool withJacobians)`, which replaces `computeError()` and `linearizeOplus()`:

- It always writes `error_` for the current estimates.
- With `withJacobians`, it writes the Jacobians as well and returns `true`, or it returns `false` if the edge has no analytic Jacobians. They are then computed numerically. Returning `true` without writing the Jacobians is an error of the edge. Jacobians of fixed vertices may be skipped.
- The return value is ignored without `withJacobians`.

```cpp
// before
void computeError() override {
  error_ = vertexXnRaw<1>()->estimate() - vertexXnRaw<0>()->estimate() - measurement_;
}
void linearizeOplus() override {
  jacobianOplusXi_ = -g2o::Matrix2::Identity();
  jacobianOplusXj_ = g2o::Matrix2::Identity();
}

// now
bool evaluate(bool withJacobians) override {
  error_ = vertexXnRaw<1>()->estimate() - vertexXnRaw<0>()->estimate() - measurement_;
  if (!withJacobians) return true;

  jacobianOplusXi_ = -g2o::Matrix2::Identity();
  jacobianOplusXj_ = g2o::Matrix2::Identity();
  return true;
}
```

Compute terms which the error and the Jacobians share before writing the error. An edge without `linearizeOplus()` returns `false`. An edge using automatic differentiation keeps `G2O_MAKE_AUTO_AD_FUNCTIONS` or `G2O_MAKE_AUTO_AD_FUNCTIONS_BY_GET`, the macros generating only one of the two functions have been removed. A class deriving from an edge overrides `evaluate()` and may call the one of its base class.

`computeError()` still exists and calls `evaluate(false)`, but it is not virtual. An old `void computeError() override` does not compile, without `override` the class is abstract since `evaluate()` is missing. An old `linearizeOplus()` without `override` compiles and is never called.

In Python, implement `evaluate(self, with_jacobians) -> bool`. Defining `compute_error()` or `linearize_oplus()` raises a `TypeError`.

### Jacobians of an edge

The optimization computes the Jacobians in a workspace shared between the edges and releases them afterwards. To read the Jacobians of an edge, compute them into a workspace owned by the edge:

```cpp
edge->computeJacobians();
const g2o::MatrixX jacobian = edge->jacobian(0);
```

`evaluate(true)` writes to the memory of a workspace, i.e., do not call it directly but use `computeJacobians()`. `computeNumericJacobians()` computes them numerically, e.g., to check analytic ones, which replaces calling `linearizeOplus()` of the base class.

### Building the linear system

The optimization makes one call per edge, `linearizeAndConstructQuadraticForm()`, which computes the Jacobians by `evaluate(true)`, updates the Hessian and releases the Jacobians. Code which linearizes edges itself can call it instead of `linearizeOplus(workspace)` and `constructQuadraticForm()`.

`BaseFixedSizedEdge` and `BaseVariableSizedEdge` declare `linearizeOplus(JacobianWorkspace&)`, `constructQuadraticForm()` and `releaseJacobians()` as `final`. To extend what happens for an edge, override `linearizeAndConstructQuadraticForm()` and call the implementation of the base class. Edges deriving directly from `OptimizableGraph::Edge` do not have to be changed.

### Parameters and caches

An edge does not have a member for its parameter anymore. It is stored in `parameters_`, and the cache is a `std::shared_ptr`:

```cpp
// before, with the members ParameterSE3Offset* offsetParam and CacheSE3Offset* cache
EdgeWithOffset::EdgeWithOffset() {
  resizeParameters(1);
  installParameter(offsetParam, 0);
}
bool EdgeWithOffset::resolveCaches() {
  g2o::ParameterVector pv(1);
  pv[0] = offsetParam;
  resolveCache(cache, (g2o::OptimizableGraph::Vertex*)_vertices[0],
               "CACHE_SE3_OFFSET", pv);
  return cache != nullptr;
}

// now, with the member std::shared_ptr<CacheSE3Offset> cache_
EdgeWithOffset::EdgeWithOffset() {
  resizeParameters(1);
  installParameter<g2o::ParameterSE3Offset>(0);
}
bool EdgeWithOffset::resolveCaches() {
  g2o::ParameterVector pv(1);
  pv[0] = parameters_[0];
  cache_ = resolveCache<g2o::CacheSE3Offset>(vertexXn<0>(), "CACHE_SE3_OFFSET",
                                             pv);
  return cache_ != nullptr;
}
```

Derive your own parameter from `g2o::BaseParameter<T>`, which stores the value. Set it by `setParam()` and access it by `param()`. Override `update()` to compute derived values.

| Before | Now |
| --- | --- |
| `ParameterSE2Offset::setOffset()`, `ParameterSE3Offset::setOffset()` | `setParam()` |
| `offset()` of these types | `param()` |
| `focal_length`, `principle_point` and `baseline` of `CameraParameters` | members of the value returned by `param()` |

### Actions

Actions receive references and return whether they were successful:

```cpp
// before
g2o::HyperGraphAction* operator()(const g2o::HyperGraph* graph,
                                  Parameters* parameters) override;
// now
bool operator()(const g2o::HyperGraph& graph, Parameters& parameters) override;
```

The same applies to `HyperGraphElementAction`. The actions for writing Gnuplot files have been removed.

## IDs

The IDs of vertices and parameters are 64 bit integers, `g2o::HyperGraph::IdType`. Replace `int` by this type or `auto` to avoid truncating an ID. The index of a vertex in the Hessian is still an `int`.

## Active edges and marginalization

Edges whose vertices are all fixed are not part of the optimization, no matter which variant of `initializeOptimization()` is used:

- `activeChi2()`, `activeRobustChi2()` and the chi2 of the verbose output do not include their constant error. This may affect termination criteria using a relative gain.
- Fixed vertices which only have such edges are not part of `activeVertices()`.
- `initializeOptimization()` returns `false` if no edge is left, e.g., if all vertices are fixed.
- `computeActiveErrors()` does not compute their error. `initializeOptimization(level)` and `initializeOptimization(EdgeSet&)` compute it once, so `chi2()` of the graph still includes it. Call `computeError()` of these edges after changing a fixed vertex or if you use `initializeOptimization(VertexSet&)` or `updateInitialization()`.

The Schur complement solves for each marginalized vertex on its own. Hence, at most one vertex of an edge may be marginalized unless the others are fixed. Such edges are typically `EdgePointXY`, `EdgePointXYZ`, `EdgeLine2DPointXY`, `EdgeSE2LotsOfXY` or `EdgeSE3LotsOfXYZ`. `optimize()` fails for them now. Call `setMarginalized(false)` for the vertices concerned or use a solver without marginalization.

`updateInitialization()` can only add edges between poses if some vertices are marginalized. It returns `false` otherwise, call `initializeOptimization()` in this case.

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

## Renamed and removed functions

| Before | Now |
| --- | --- |
| `OptimizationAlgorithm::OK`, `Fail`, `Terminate` | `kOk`, `kFail`, `kTerminate` |
| `HyperGraph::HGET_VERTEX`, ... | `HyperGraph::kHgetVertex`, ... |
| `HyperGraph::UnassignedId`, `InvalidId` | `HyperGraph::kUnassignedId`, `kInvalidId` |
| `OptimizableGraph::AT_PREITERATION`, ... | `OptimizableGraph::ActionType::kAtPreiteration`, ... |
| `Vertex::hessian(i, j)`, `Vertex::b(i)` | `hessianMap()(i, j)`, `bMap()(i)` |
| `Vertex::solveDirect()` returning the determinant | returns whether solving succeeded |
| `Vertex::tempIndex()`, `setTempIndex()` | `hessianIndex()`, `setHessianIndex()` |
| `Edge::createFrom()`, `createTo()` | `createVertex(0)`, `createVertex(1)` |
| `EdgeSE2LotsOfXY::setSize()`, `EdgeSE3LotsOfXYZ::setSize()` | `resize()` |
| `VertexSE3::setEstimateFromSE3Quat()`, `estimateAsSE3Quat()` | `setEstimate()` and `estimate()` using `g2o::internal::fromSE3Quat()` and `toSE3Quat()` |
| `Edge_V_V_GICP`, `Edge_XYZ_VSC` | `EdgeVVGicp`, `EdgeXyzVsc` |
| `removeVertex(v, detach)` | `removeVertex(v)`, which removes the edges of the vertex |
| `detachVertex()`, `mergeVertices()`, `Vertex::graph()`, `Edge::graph()` | removed |
| `VertexSE3Euler`, `EdgeSE3Euler`, `ParameterStereoCamera` | removed |

## Files and libraries

- The `.hpp` files have been merged into the header with the same name, e.g., `g2o/core/block_solver.h`.
- The headers including all the types of a library have been removed, e.g., `g2o/types/slam2d/types_slam2d.h` and `g2o/types/slam3d/types_slam3d.h`. Include the headers of the vertices and edges used by your code, e.g., `g2o/types/slam2d/vertex_se2.h`.
- `g2o/core/ownership.h`, `g2o/core/io_helper.h`, `g2o/stuff/command_args.h`, `g2o/stuff/color_macros.h` and `g2o/stuff/opengl_wrapper.h` have been removed. The programs of g2o use [CLI11](https://github.com/CLIUtils/CLI11) to parse the command line.
- The simulator is a library, see `g2o/simulator`.
- The example `g2o_hierarchical` has been removed.
- The Python bindings are part of this repository, see [python/README.md](../python/README.md).

## Building

- CMake 3.15 is required. The visualization and `g2o_viewer` require Qt 6. libQGLViewer is no longer used.
- The options `G2O_NO_IMPLICIT_OWNERSHIP_OF_OBJECTS`, `G2O_FAST_MATH`, `BUILD_WITH_MARCH_NATIVE` and `BUILD_CODE_COVERAGE` have been removed. Pass the flags of the compiler by `CMAKE_CXX_FLAGS`, e.g., `-DCMAKE_CXX_FLAGS="-march=native"`. Compile your own code with the same `-march`, otherwise the alignment used by Eigen may differ.
- Projects using the static libraries with CHOLMOD have to enable the language C, e.g., `project(name LANGUAGES C CXX)`.

## Releases

Releases are tagged with their version, e.g., `v3.0.0`, instead of the date (`20241228_git`).
The libraries, the CMake package and g2opy share the same version. `script/prepare_release.py` sets it for a release.
