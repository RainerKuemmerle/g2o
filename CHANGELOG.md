# Changelog

The version applies to the C++ libraries, the CMake package, and g2opy.

## 3.0.0 (unreleased)

See the [migration guide](doc/migration.md) when updating from a release of the `master` branch (`20241228_git` or older). The following lists the changes since g2opy 2.3.0.

### Breaking changes

- The IDs of vertices and parameters are 64 bit integers (`HyperGraph::IdType`).
- `SparseBlockMatrix` cannot be copied. `clone()`, `multiply()` and `symmPermutation()` return a `std::unique_ptr`. `slice()` has been removed.
- `createVertex()` of an edge returns a `std::shared_ptr`.
- `setForceStopFlag()` takes a pointer to `std::atomic<bool>`.
- `HyperDijkstra`, `EstimatePropagator` and the cost functions for propagating an estimate take the graph by reference.
- `OptimizationAlgorithmDogleg` takes a `std::unique_ptr<Solver>` and throws `std::invalid_argument` if it is not a block solver.
- `instance()` of `Factory`, `RobustKernelFactory`, `OptimizationAlgorithmFactory` and `HyperGraphActionLibrary` returns a reference. `destroy()` has been removed.
- The copy operations of `HyperGraph` are deleted.

### Added

- JSON and binary files contain the version of the format. Files without a version can still be loaded.
- CMake option `G2O_SANITIZE` to build with sanitizers, e.g., `-DG2O_SANITIZE=address,undefined`.
- Vertices and edges can store values in addition to the estimate or the measurement, see `additionalValues()`.
- Levenberg-Marquardt can damp each variable by its own diagonal entry as Ceres does, see `setDamping()` or the property `damping`. The default is unchanged.
- `LinearSolverBlockCholesky`, a sparse Cholesky solver working on blocks of fixed size, and the algorithms `gn_fix3_2_block_eigen`, `gn_fix6_3_block_eigen`, `gn_fix7_3_block_eigen` and their `lm_` variants using it.

### Changed

- Levenberg-Marquardt starts with a 100 times smaller damping, 1e-7 instead of 1e-5 times the largest entry on the diagonal of H. Use `setUserLambdaInit()` or the property `initialLambda` to choose it yourself.
- Computing marginals is faster, in particular if only a few blocks are requested.
- Building the linear system is faster for edges with a fixed number of vertices.
- The sparse Cholesky solvers compare several orderings of the blocks if the decomposition is expensive, which reduces the fill-in.

### Fixed

- Marginals could be wrong for systems having more than 65536 rows.
- Copying a `SparseBlockMatrix` freed its memory twice.
- The parameters of the camera were lost when saving or loading `VertexCam`, `VertexSim3Expmap`, `EdgeSE3ProjectXYZ`, `EdgeStereoSE3ProjectXYZ` and their variants for optimizing only the pose.
- `EdgeStereoSE3ProjectXYZ` and `EdgeStereoSE3ProjectXYZOnlyPose` partly used single precision to project a point.
- `find_package(g2o)` failed if g2o was built with OpenGL, or as a static library with CHOLMOD or JSON.
- `removeVertex()` kept the edges of the vertex, i.e., the vertex was still part of the optimization.
- `changeId()` lost the vertex, if the new ID was already in use.
- `addEdge()` kept an edge in the graph after failing to resolve its parameters or caches.
- Using an `EstimatePropagator` more than once crashed.
- Gauss-Newton modified the estimate although solving the linear system failed.
- Dogleg ignored the landmarks in the linear model if using the Schur complement.
- Marginals included the damping factor of Levenberg if using the Schur complement. Requesting the marginals of a fixed or marginalized vertex accessed invalid memory, it returns `false` now.
- The weight of the DCS kernel was negative for outliers. Its cost now includes the term for the switch variable.
- Saving a `.g2o` file only stored six digits.
- Quaternions of `VertexSE3`, `EdgeSE3`, and other types using `Isometry3` were not normalized after loading. The optimization converged to a wrong result, if the file only has a few digits.
- `computeInitialGuess()` and the option `--guess` depended on the memory layout. The result is reproducible now.
- Loading a file could crash or read invalid memory for lines having only whitespace and for elements with a wrong number of values.
- `EdgeLine2D` did not normalize the angle of the error.
- Simulator: The line and the point-line sensor for 2D segments observed the segments which are not visible, and clipping a segment at the maximum range returned the wrong end point.
- Simulator: The measurements of the depth sensor had no noise.
- Simulator: `Simulator3D` ignored the seed for some random numbers, moved by an uninitialized translation when turning at the border, and `sampleGaussian()` mixed values of different generators.
- `StructureOnlySolver` accessed invalid memory for edges with more than two vertices.
- `g2o` command line: crashed for an unknown robust kernel, for `--stats` without optimizing, and if the directory of the types or solvers does not exist. A failure of the solver was not reported.
- `EdgeSE3Line3D` ignored the offset of the sensor. This changes the result, if the offset is not the identity.
- The CHOLMOD solver did not report a failure for an indefinite matrix.
- Simulator: The noise of the sensors did not depend on the seed and was the same sequence for each sensor.
- `SparseOptimizerTerminateAction` left a dangling pointer in the optimizer after destroying the action. Actions can use `setForceStop()` of the optimizer to stop iterating.
- Loading a `.g2o` file assigned the data and the level of an unknown or invalid element to the element before.
- g2opy: `compute_marginals()` raised a `TypeError`.
- g2opy: `set_force_stop_flag()` had no effect.
- g2opy: Setting the estimate of a vertex kept every former value in memory.
- g2opy: The graph and the world of a simulator were not kept alive.
