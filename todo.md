[ ] EdgeSE2PointXYOffset ignores the offset of the sensor in the error and in setMeasurementFromState() (w2lMatrix() instead of w2nMatrix()), only the Jacobian with respect to the angle considers its rotation. Test it with a rotated offset
[ ] EdgeSim3: the analytic Jacobian enabled by G2O_SIM3_JACOBIAN does not compile (_jacobianOplusXi), fix and test it or remove it
[ ] OpenMP: computeNumericJacobians() shifts the estimates of vertices while other threads evaluate edges connected to the same vertices
[ ] IMU preintegration types
[ ] constraints: bounds on variables, hard equality / inequality constraints
[ ] graduated non-convexity: annealing schedule for the robust kernels
[ ] incremental solving in the core library (only available as the GPL example g2o_incremental)
[ ] supernodes for the block Cholesky solver: only pays off with AVX2 / FMA kernels selected at runtime, keep the current code for graphs with little fill-in (prototype in the local branch pymem-block-cholesky-supernodes)
[x] Investigate whether g2o/types/slam3d/se3quat.cpp itself should be corrected so the abs(d) > 0.99999 branch is no longer shared by near-identity and near-pi rotations.
[ ] updateCache into CRTP/functor to avoid call of virtual method
[ ] Investigate CRTP for edges
[x] unit test for Schur complement
[x] update py_base_vertex/edge to map now common methods
[x] common functions to wrap edge/vertex possible?
[ ] build only one library instead of multiple?
[ ] remove dynamic loading of wildcard libs from g2o/g2o_viewer
[x] update ID to int64
[x] drop cereal (replace with json directly, drop xml)
[x] install json on Windows CI
[x] wrap io_format.h to python
[x] wrap simulator into library
[x] add config types for simulation
[x] add tests for simulator
[x] add python wrapper for simulator
[ ] Add typing for parameters to template?
[ ] Add fixed size types for pure python problems
[ ] Re-work python wrapping for parameters, templated base param
[x] Test load/save for VertexCam (camera and baseline seem missing from traits)
[ ] use cmakedefine01 for compile flags in config
[ ] add test for setData / getData on the graph
[ ] Use FakeDependency in Traits
[x] wrap abstract graph to python and update save wrapper
[x] CPack config
[x] Create parameter type for ParameterCamera to support load/save
[x] Refactor Data container. Can it be a container instead of linked list?
[x] EdgeSE2TwoPointsXY, EdgeSE2PointXYCalib can be fixed size edges -> IO test
[x] IO test fixture including parameter
[x] Type Based Tests for Jacobian
[x] support saving VectorX and MatrixX in G2O format
[x] update python optimizable graph wrapper (save/load) with format
[x] add version number for file format
[x] fix core API with exports for MSVC
[x] test save/load of dynamic vertex
[x] test save/load of dynamic edge
[x] binary format for save/load
[x] XML format for save/load
[x] ParameterContainer remove read/write
[x] remove read/write methods for vertex / edge
