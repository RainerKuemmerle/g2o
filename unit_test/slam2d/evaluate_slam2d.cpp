// g2o - General Graph Optimization
// All rights reserved.

#include <memory>

#include "gtest/gtest.h"
#include "unit_test/test_helper/evaluate_consistency.h"
#include "unit_test/test_helper/random_state.h"

#include "g2o/core/optimizable_graph.h"
#include "g2o/types/slam2d/edge_pointxy.h"
#include "g2o/types/slam2d/edge_se2.h"
#include "g2o/types/slam2d/edge_se2_lotsofxy.h"
#include "g2o/types/slam2d/edge_se2_offset.h"
#include "g2o/types/slam2d/edge_se2_pointxy.h"
#include "g2o/types/slam2d/edge_se2_pointxy_bearing.h"
#include "g2o/types/slam2d/edge_se2_pointxy_calib.h"
#include "g2o/types/slam2d/edge_se2_pointxy_offset.h"
#include "g2o/types/slam2d/edge_se2_prior.h"
#include "g2o/types/slam2d/edge_se2_twopointsxy.h"
#include "g2o/types/slam2d/edge_se2_xyprior.h"
#include "g2o/types/slam2d/edge_xy_prior.h"
#include "g2o/types/slam2d/parameter_se2_offset.h"
#include "g2o/types/slam2d/vertex_point_xy.h"
#include "g2o/types/slam2d/vertex_se2.h"
#include "g2o/types/slam2d_addons/edge_line2d.h"
#include "g2o/types/slam2d_addons/vertex_line2d.h"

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

  void addOffset(int id, const SE2& value = RandomValue<SE2>::create()) {
    auto offset = std::make_shared<ParameterSE2Offset>();
    offset->setId(id);
    offset->setParam(value);
    graph.addParameter(offset);
  }
};

void randomize(VertexSE2& v) { v.setEstimate(RandomValue<SE2>::create()); }
void randomize(VertexPointXY& v) { v.setEstimate(Vector2::Random()); }
void randomize(VertexLine2D& v) {
  const Vector2 line = Vector2::Random();
  v.setTheta(line.x());
  v.setRho(line.y());
}

template <typename EdgeType>
void randomizeMeasurement(EdgeType& e) {
  e.setMeasurement(RandomValue<typename EdgeType::Measurement>::create());
}
void randomizeMeasurement(EdgeLine2D& e) {
  e.setMeasurement(Vector2(Vector2::Random()));
}

//! check an edge whose vertices are of the given types
template <typename EdgeType, typename... VertexTypes>
void check(Scene& scene, const std::shared_ptr<EdgeType>& e, bool analytic,
           const std::shared_ptr<VertexTypes>&... vertices) {
  int i = 0;
  (e->setVertex(i++, vertices), ...);
  ASSERT_TRUE(scene.graph.addEdge(e));
  for (int k = 0; k < kTrials; ++k) {
    (randomize(*vertices), ...);
    randomizeMeasurement(*e);
    expectConsistentEvaluationForFixed(*e, analytic);
  }
}
}  // namespace

TEST(Slam2D, EvaluateEdgeSE2) {
  Scene s;
  auto e = std::make_shared<EdgeSE2>();
  auto v1 = s.add<VertexSE2>(0);
  auto v2 = s.add<VertexSE2>(1);
  check(s, e, true, v1, v2);
  // the error itself, computed independently
  e->computeError();
  const Vector3 expected =
      (e->measurement().inverse() * v1->estimate().inverse() * v2->estimate())
          .toVector();
  EXPECT_TRUE(e->error().isApprox(expected, 1e-10));
}

TEST(Slam2D, EvaluateEdgeSE2PointXY) {
  Scene s;
  auto e = std::make_shared<EdgeSE2PointXY>();
  auto v1 = s.add<VertexSE2>(0);
  auto v2 = s.add<VertexPointXY>(1);
  check(s, e, true, v1, v2);
  e->computeError();
  const Vector2 expected =
      v1->estimate().inverse() * v2->estimate() - e->measurement();
  EXPECT_TRUE(e->error().isApprox(expected, 1e-10));
}

TEST(Slam2D, EvaluateBinaryAndUnaryEdges) {
  Scene s;
  auto pose = s.add<VertexSE2>(0);
  auto pose2 = s.add<VertexSE2>(1);
  auto point = s.add<VertexPointXY>(2);
  auto point2 = s.add<VertexPointXY>(3);
  auto line = s.add<VertexLine2D>(4);
  auto line2 = s.add<VertexLine2D>(5);
  check(s, std::make_shared<EdgeSE2PointXYBearing>(), true, pose, point);
  check(s, std::make_shared<EdgeSE2Prior>(), true, pose);
  check(s, std::make_shared<EdgeSE2XYPrior>(), true, pose);
  check(s, std::make_shared<EdgeXYPrior>(), true, point);
  check(s, std::make_shared<EdgePointXY>(), true, point, point2);
  check(s, std::make_shared<EdgeLine2D>(), true, line, line2);
  check(s, std::make_shared<EdgeSE2PointXYCalib>(), false, pose, point, pose2);
}

TEST(Slam2D, EvaluateEdgesWithOffset) {
  Scene s;
  auto pose = s.add<VertexSE2>(0);
  auto pose2 = s.add<VertexSE2>(1);
  auto point = s.add<VertexPointXY>(2);
  s.addOffset(0);
  s.addOffset(1);

  // Without a rotation: the error of EdgeSE2PointXYOffset ignores the offset,
  // but its Jacobian with respect to the angle is rotated by it.
  s.addOffset(2, SE2(0.3, -0.2, 0.));
  auto pointEdge = std::make_shared<EdgeSE2PointXYOffset>();
  pointEdge->setParameterId(0, 2);
  check(s, pointEdge, true, pose, point);

  auto poseEdge = std::make_shared<EdgeSE2Offset>();
  poseEdge->setParameterId(0, 0);
  poseEdge->setParameterId(1, 1);
  check(s, poseEdge, false, pose, pose2);
}

TEST(Slam2D, EvaluateEdgeSE2TwoPointsXY) {
  Scene s;
  auto pose = s.add<VertexSE2>(0);
  auto point = s.add<VertexPointXY>(1);
  auto point2 = s.add<VertexPointXY>(2);
  check(s, std::make_shared<EdgeSE2TwoPointsXY>(), false, pose, point, point2);
}

TEST(Slam2D, EvaluateEdgeSE2LotsOfXY) {
  Scene s;
  auto pose = s.add<VertexSE2>(0);
  auto point = s.add<VertexPointXY>(1);
  auto point2 = s.add<VertexPointXY>(2);
  auto e = std::make_shared<EdgeSE2LotsOfXY>();
  e->resize(3);
  e->setVertex(0, pose);
  e->setVertex(1, point);
  e->setVertex(2, point2);
  for (int k = 0; k < kTrials; ++k) {
    randomize(*pose);
    randomize(*point);
    randomize(*point2);
    e->setMeasurement(VectorX::Random(4));
    // the zero blocks are not written for a fixed vertex
    expectConsistentEvaluation(*e, true);
  }
}
