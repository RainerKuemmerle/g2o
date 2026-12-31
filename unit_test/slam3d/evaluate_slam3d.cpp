// g2o - General Graph Optimization
// All rights reserved.

#include <memory>

#include "gtest/gtest.h"
#include "unit_test/test_helper/evaluate_consistency.h"
#include "unit_test/test_helper/random_state.h"

#include "g2o/core/optimizable_graph.h"
#include "g2o/types/slam3d/edge_pointxyz.h"
#include "g2o/types/slam3d/edge_se3.h"
#include "g2o/types/slam3d/edge_se3_lotsofxyz.h"
#include "g2o/types/slam3d/edge_se3_offset.h"
#include "g2o/types/slam3d/edge_se3_pointxyz.h"
#include "g2o/types/slam3d/edge_se3_pointxyz_depth.h"
#include "g2o/types/slam3d/edge_se3_pointxyz_disparity.h"
#include "g2o/types/slam3d/edge_se3_prior.h"
#include "g2o/types/slam3d/edge_se3_xyzprior.h"
#include "g2o/types/slam3d/edge_xyz_prior.h"
#include "g2o/types/slam3d/parameter_camera.h"
#include "g2o/types/slam3d/parameter_se3_offset.h"
#include "g2o/types/slam3d/vertex_pointxyz.h"
#include "g2o/types/slam3d/vertex_se3.h"

using namespace g2o;            // NOLINT
using namespace g2o::internal;  // NOLINT

namespace {
constexpr int kTrials = 100;

struct Scene {
  OptimizableGraph graph;

  template <typename VertexType>
  std::shared_ptr<VertexType> add(int id) {
    auto v = std::make_shared<VertexType>();
    v->setId(id);
    graph.addVertex(v);
    return v;
  }

  std::shared_ptr<ParameterSE3Offset> addOffset(int id) {
    auto offset = std::make_shared<ParameterSE3Offset>();
    offset->setId(id);
    offset->setParam(randomIsometry3());
    graph.addParameter(offset);
    return offset;
  }
};

void randomize(VertexSE3& v) { v.setEstimate(randomIsometry3()); }
void randomize(VertexPointXYZ& v) { v.setEstimate(Vector3::Random()); }

//! check an edge whose vertices are of the given types
template <typename EdgeType, typename... VertexTypes>
void check(Scene& scene, const std::shared_ptr<EdgeType>& e, bool analytic,
           const std::shared_ptr<VertexTypes>&... vertices) {
  int i = 0;
  (e->setVertex(i++, vertices), ...);
  ASSERT_TRUE(scene.graph.addEdge(e));
  for (int k = 0; k < kTrials; ++k) {
    (randomize(*vertices), ...);
    e->setMeasurement(RandomValue<typename EdgeType::Measurement>::create());
    expectConsistentEvaluationForFixed(*e, analytic);
  }
}

//! check an edge observing a point by a camera
template <typename EdgeType>
void checkCamera(bool analytic) {
  Scene s;
  auto pose = s.add<VertexSE3>(0);
  auto point = s.add<VertexPointXYZ>(1);
  auto camera = std::make_shared<ParameterCamera>();
  camera->setId(0);
  s.graph.addParameter(camera);
  auto e = std::make_shared<EdgeType>();
  e->setVertex(0, pose);
  e->setVertex(1, point);
  e->setParameterId(0, 0);
  ASSERT_TRUE(s.graph.addEdge(e));
  for (int k = 0; k < kTrials; ++k) {
    const CameraWithOffset cam(randomIsometry3(), 1, 1, 0.5, 0.5);
    camera->setParam(cam);
    randomize(*pose);
    // in front of the camera
    point->setEstimate(pose->estimate() * cam.offset() *
                       (Vector3::Random() + Vector3(0., 0., 4.)));
    e->setMeasurement(Vector3::Random());
    expectConsistentEvaluationForFixed(*e, analytic);
  }
}
}  // namespace

TEST(Slam3D, EvaluatePoseEdges) {
  Scene s;
  auto pose = s.add<VertexSE3>(0);
  auto pose2 = s.add<VertexSE3>(1);
  check(s, std::make_shared<EdgeSE3>(), true, pose, pose2);
}

TEST(Slam3D, EvaluateEdgesWithOffset) {
  Scene s;
  auto pose = s.add<VertexSE3>(0);
  auto pose2 = s.add<VertexSE3>(1);
  auto point = s.add<VertexPointXYZ>(2);
  s.addOffset(0);
  s.addOffset(1);

  auto edge = std::make_shared<EdgeSE3Offset>();
  edge->setParameterId(0, 0);
  edge->setParameterId(1, 1);
  check(s, edge, true, pose, pose2);

  auto prior = std::make_shared<EdgeSE3Prior>();
  prior->setParameterId(0, 0);
  check(s, prior, true, pose);

  auto observation = std::make_shared<EdgeSE3PointXYZ>();
  observation->setParameterId(0, 0);
  check(s, observation, true, pose, point);
}

TEST(Slam3D, EvaluateCameraEdges) {
  checkCamera<EdgeSE3PointXYZDepth>(true);
  checkCamera<EdgeSE3PointXYZDisparity>(true);
}

TEST(Slam3D, EvaluatePointEdgesAndPriors) {
  Scene s;
  auto pose = s.add<VertexSE3>(0);
  auto point = s.add<VertexPointXYZ>(1);
  auto point2 = s.add<VertexPointXYZ>(2);
  check(s, std::make_shared<EdgePointXYZ>(), true, point, point2);
  check(s, std::make_shared<EdgeXYZPrior>(), true, point);
  s.addOffset(0);
  auto prior = std::make_shared<EdgeSE3XYZPrior>();
  prior->setParameterId(0, 0);
  check(s, prior, true, pose);
}

TEST(Slam3D, EvaluateEdgeSE3LotsOfXYZ) {
  Scene s;
  auto pose = s.add<VertexSE3>(0);
  auto point = s.add<VertexPointXYZ>(1);
  auto point2 = s.add<VertexPointXYZ>(2);
  auto e = std::make_shared<EdgeSE3LotsOfXYZ>();
  e->resize(3);
  e->setVertex(0, pose);
  e->setVertex(1, point);
  e->setVertex(2, point2);
  for (int k = 0; k < kTrials; ++k) {
    randomize(*pose);
    randomize(*point);
    randomize(*point2);
    e->setMeasurement(VectorX::Random(6));
    expectConsistentEvaluation(*e, true);
  }
}
