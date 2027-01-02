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
- g2opy: `map_hessian_memory()` of the edges, `JacobianWorkspace.workspace_for_vertex()`, `Solver.x()` and `Solver.b()` have been removed. They converted a pointer to a single number.
- The copy operations of `HyperGraph` are deleted.
- `VertexSCam` does not derive from `VertexSE3` anymore. `EdgeVVGicpSCam` replaces `EdgeVVGicp` for GICP between two cameras.
- Edges whose vertices are all fixed are not active anymore. `activeChi2()` and the chi2 printed by the optimization do not include them, and `initializeOptimization()` returns `false` if no edge is left.
- The optimization fails if an edge connects two or more marginalized vertices which are not fixed.
- The optimization releases the Jacobians of an edge after using them, `jacobian(i)` of the edge is empty afterwards.
- An edge implements `bool evaluate(bool withJacobians)` instead of `computeError()` and `linearizeOplus()`, see the [migration guide](doc/migration.md#evaluating-an-edge). It always writes `error_`, with `withJacobians` also the Jacobians, or returns `false` to have them computed numerically:

  ```cpp
  // before
  void computeError() override { error_ = ...; }
  void linearizeOplus() override { jacobianOplusXi_ = ...; }

  // now
  bool evaluate(bool withJacobians) override {
    error_ = ...;
    if (!withJacobians) return true;  // return false without analytic Jacobians
    jacobianOplusXi_ = ...;
    return true;
  }
  ```

- `computeError()` of an edge is not virtual anymore, `linearizeOplus()` without arguments has been removed. `computeNumericJacobians()` computes numeric Jacobians. `linearizeOplus(JacobianWorkspace&)` computes the error as well.
- The macros `G2O_MAKE_AUTO_AD_COMPUTEERROR` and `G2O_MAKE_AUTO_AD_LINEARIZEOPLUS`, their `_BY_GET` variants, `AutoDifferentiation::computeError()` and `AutoDifferentiation::linearize()` have been removed. `G2O_MAKE_AUTO_AD_FUNCTIONS` and `G2O_MAKE_AUTO_AD_FUNCTIONS_BY_GET` generate `evaluate()`.
- g2opy: A custom edge implements `evaluate(self, with_jacobians) -> bool` instead of `compute_error()` and `linearize_oplus()`, defining those raises a `TypeError`. `linearize_oplus()` of the edges has been removed, use `compute_jacobians()` or `compute_numeric_jacobians()`.
- `BaseFixedSizedEdge` and `BaseVariableSizedEdge` declare `linearizeOplus(JacobianWorkspace&)` and `constructQuadraticForm()` as `final`. Override `linearizeAndConstructQuadraticForm()` instead, which the optimization calls once per edge.
- `Solver::buildSystem()` evaluates the errors of the active edges along with the Jacobians and has to run the compute error actions, see `SparseOptimizer::performComputeErrorActions()`. `linearizeAndConstructQuadraticForm()` of an edge does not need a preceding `computeError()`.
- The batch statistics count the errors computed while building the system to `timeQuadraticForm` instead of `timeResiduals`.
- `robustKernel()` and `parameter()` of an edge return a const reference to the `std::shared_ptr`.
- `computeEdgeSE3Gradient()` and `computeEdgeSE3PriorGradient()` take the inverse of the measurement and return the error vector instead of the transformation.

### Added

- JSON and binary files contain the version of the format. Files without a version can still be loaded.
- CMake option `G2O_SANITIZE` to build with sanitizers, e.g., `-DG2O_SANITIZE=address,undefined`.
- Vertices and edges can store values in addition to the estimate or the measurement, see `additionalValues()`.
- Levenberg-Marquardt can damp each variable by its own diagonal entry as Ceres does, see `setDamping()` or the property `damping`. The default is unchanged.
- `LinearSolverBlockCholesky`, a sparse Cholesky solver working on blocks of fixed size, and the algorithms `gn_fix3_2_block_eigen`, `gn_fix6_3_block_eigen`, `gn_fix7_3_block_eigen` and their `lm_` variants using it. It uses AVX2 and FMA for blocks of size 6x6 if the CPU supports them, independent of the compiler flags.
- g2opy: `AbstractGraph` to read, edit and write graph files without creating vertices and edges.
- g2opy: `LinearSolverBlockCholeskySE2`, `LinearSolverBlockCholeskySE3` and `LinearSolverBlockCholeskySim3`.
- g2opy: Further settings and states of Levenberg-Marquardt and Dogleg, e.g., `set_user_lambda_init()`.
- `removeVertices()` removes a set of vertices and their edges visiting all the edges only once, g2opy: `remove_vertices()`.
- g2opy: `save_subset()`. `load()` and `save()` accept any path-like filename.
- `computeJacobians()` computes the Jacobians of a single edge outside of an optimization, `releaseJacobians()` unmaps them.
- Classes deriving from `VertexSE2` or `VertexSE3` can override `updateCacheImpl()`, which is called after each change of the estimate.
- g2opy: `compute_jacobians()`, `create_vertex_edge_lookup()`, `CameraWithOffset` and `HyperGraphAction.ParametersIteration`.

### Changed

- Fewer atomic reference counts in the optimization and no allocations for the estimates in automatic differentiation.
- Within `optimize()` errors which are known are not computed again for the terminate action, the verbose output and the batch statistics, e.g., after an accepted step of Levenberg-Marquardt. Compute error actions run only if the errors are computed. Actions can use `computeActiveErrorsIfOutdated()`.
- Errors and Jacobians are evaluated together, which the optimization algorithms use instead of computing all errors before linearizing. The common pose graph and bundle adjustment edges and edges using automatic differentiation share the terms of both.
- Levenberg-Marquardt starts with a 100 times smaller damping, 1e-7 instead of 1e-5 times the largest entry on the diagonal of H. Use `setUserLambdaInit()` or the property `initialLambda` to choose it yourself.
- Computing marginals is faster, in particular if only a few blocks are requested.
- Building the linear system is faster for edges with a fixed number of vertices.
- The errors and Jacobians of `EdgeSE2` and the Jacobians of `EdgeSE3`, `EdgeSE3Offset` and `EdgeSE3Prior` are computed faster, the error of `EdgeSE2PointXY` as well.
- `numConnectedComponents()` and `isConnected()` are much faster for graphs having many components, the time was quadratic in their number.
- The batch statistics have one entry per iteration which was run instead of one per requested iteration. Times and iteration counts are the sums over the trials of an iteration.
- `G2OBatchStatistics::globalStats()` is not set anymore after `optimize()` computing batch statistics.
- The sparse Cholesky solvers compare several orderings of the blocks if the decomposition is expensive, which reduces the fill-in.
- The linear solvers and the block solver report a failure if the solution is not finite, e.g., due to NaN or a singular landmark. PCG also fails for a matrix which is not positive definite. The algorithms keep the estimate.

### Fixed

- Marginals could be wrong for systems having more than 65536 rows.
- `jacobian()`, `setJacobian()` and the numeric and automatic linearization of an edge accessed invalid memory unless the edge was linearized with a workspace before.
- g2opy: Accessing the Jacobians of an edge could crash. `jacobian_oplus_xi` and `jacobian_oplus_xj` return a read-only copy.
- g2opy: The type stubs were invalid, some methods could not be called due to unknown types, and return values which can be `None` were not marked.
- Copying a `SparseBlockMatrix` freed its memory twice.
- The parameters of the camera were lost when saving or loading `VertexCam`, `VertexSim3Expmap`, `EdgeSE3ProjectXYZ`, `EdgeStereoSE3ProjectXYZ` and their variants for optimizing only the pose.
- `EdgeStereoSE3ProjectXYZ` and `EdgeStereoSE3ProjectXYZOnlyPose` partly used single precision to project a point.
- `find_package(g2o)` failed if g2o was built with OpenGL, or as a static library with CHOLMOD or JSON.
- The installed shared libraries find each other without `LD_LIBRARY_PATH`, and the install can be moved.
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
- Edges which are not active, e.g., on another level, added blocks to the Schur complement, which slowed down solving.
- `findActiveEdge()` and `findActiveVertex()` missed elements after `updateInitialization()`.
- `computeInitialGuess()` used priors which are not active, and `StructureOnlySolver` set as the algorithm of an optimizer used edges which are not active.
- `g2o` command line: crashed for an unknown robust kernel, for `--stats` without optimizing, and if the directory of the types or solvers does not exist. A failure of the solver was not reported.
- `EdgeSE3Line3D` ignored the offset of the sensor. This changes the result, if the offset is not the identity.
- OpenMP: Computing numeric Jacobians shifted the estimates of vertices while other threads evaluated edges connected to them. The vertices have a shared and an exclusive lock, see `lockShared()` and `lock()`.
- OpenMP: Edges connecting the same vertices in opposite order wrote to their common block of the Hessian at the same time.
- `SE3Quat::log()` returned NaN or a wrong result for rotations by pi or very close to it, which affected `EdgeSE3Expmap`.
- `Sim3::log()` had the same problem, which affected `EdgeSim3`.
- `VertexSCam` did not update its transformations after `pop()` and `setEstimate()`, g2opy: `set_estimate()`.
- The CHOLMOD solver did not report a failure for an indefinite matrix.
- g2opy: `SparseOptimizer.update()` only accepted a single number and read invalid memory. It takes an array of the size of the system now.
- g2opy: Passing a linear solver or a block solver a second time crashed the interpreter. It raises a `ValueError` now.
- g2opy: Indices of blocks which are out of range accessed invalid memory in `SparseBlockMatrixX`.
- g2opy: `find_active_vertex()` and `find_active_edge()` always raised a `TypeError`.
- g2opy: Most constructors of `Quaternion`, `AngleAxis`, `Rotation2d`, `Isometry2d`, `Isometry3d`, `CameraParameters` and the default constructors of the robust kernels raised a `TypeError`.
- g2opy: `Factory.construct()` raised a `TypeError`. It returns `None` for an unknown tag.
- g2opy: `set_jacobian()` of edges with a variable number of vertices rejected row-major arrays such as `np.eye(3)`.
- g2opy: Matrices of a wrong size for a Jacobian, the information of an edge or `Isometry2d.set_rotation()` with a quaternion aborted the interpreter.
- Simulator: The noise of the sensors did not depend on the seed and was the same sequence for each sensor.
- `SparseOptimizerTerminateAction` left a dangling pointer in the optimizer after destroying the action. Actions can use `setForceStop()` of the optimizer to stop iterating.
- Loading a `.g2o` file assigned the data and the level of an unknown or invalid element to the element before.
- g2opy: `compute_marginals()` raised a `TypeError`.
- g2opy: `set_force_stop_flag()` had no effect.
- g2opy: Setting the estimate of a vertex kept every former value in memory.
- g2opy: The graph and the world of a simulator were not kept alive.
- Edges connecting several marginalized vertices led to a wrong solution or an assertion with the Schur complement.
- `updateInitialization()` returns `false` instead of crashing or ignoring the edge, if a marginalized vertex or one of its edges is added, or any vertex while the Schur complement is used.
- `initializeOptimization(level)` and `initializeOptimization(EdgeSet&)` kept the edges between fixed vertices, in contrast to the other variants.
- The optimization crashed if all poses were fixed and only marginalized vertices were left.
- Dogleg used all its trials and shrunk the trust region to almost zero if started at the optimum. It crashed or computed NaN for some indefinite systems.
- `computeMarginals()` returned `true` for covariances containing NaN or Inf.
- g2opy: `oplus()` of a vertex and `VertexSCam.oplus_impl()` did not check the size of the array and read invalid memory. A wrong size raises a `ValueError`.
- `addGraph()` duplicated the internal IDs of the edges and silently dropped elements with a clashing ID. It returns `false` and leaves both graphs unchanged now.
- The Hessian of a vertex referred to freed memory after the solver was destroyed or the structure was rebuilt. `hessianMap()` is empty and `solveDirect()` returns `false` if the Hessian is not mapped, g2opy: `hessian()` of such a vertex crashed.
- Levenberg-Marquardt and Dogleg did not shorten a step which led to an error of NaN.
- Edges missing a vertex, e.g., after `setEdgeVertex(e, i, nullptr)`, crashed `gaugeFreedom()`, `createVertexEdgeLookup()` and everything using it, e.g., `computeInitialGuess()` and `HyperDijkstra`. Such edges are ignored by the optimization.
- Batch statistics: times of Levenberg-Marquardt were replaced by the ones of the last trial, Dogleg did not report the time for solving and updating, and the errors computed by the trials were not timed.
