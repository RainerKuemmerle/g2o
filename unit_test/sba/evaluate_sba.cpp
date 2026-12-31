// g2o - General Graph Optimization
// All rights reserved.

#include <memory>

#include "gtest/gtest.h"
#include "unit_test/test_helper/evaluate_consistency.h"
#include "unit_test/test_helper/random_state.h"

#include "g2o/core/optimizable_graph.h"
#include "g2o/types/sba/edge_project_p2mc.h"
#include "g2o/types/sba/edge_project_p2sc.h"
#include "g2o/types/sba/edge_project_psi2uv.h"
#include "g2o/types/sba/edge_project_stereo_xyz.h"
#include "g2o/types/sba/edge_project_stereo_xyz_onlypose.h"
#include "g2o/types/sba/edge_project_xyz.h"
#include "g2o/types/sba/edge_project_xyz2uv.h"
#include "g2o/types/sba/edge_project_xyz2uvu.h"
#include "g2o/types/sba/edge_project_xyz_onlypose.h"
#include "g2o/types/sba/edge_sba_cam.h"
#include "g2o/types/sba/edge_sba_scale.h"
#include "g2o/types/sba/edge_se3_expmap.h"
#include "g2o/types/sba/parameter_cameraparameters.h"
#include "g2o/types/sba/vertex_cam.h"
#include "g2o/types/sba/vertex_se3_expmap.h"
#include "g2o/types/slam3d/vertex_pointxyz.h"

using namespace g2o;            // NOLINT
using namespace g2o::internal;  // NOLINT

namespace {
struct Scene {
  OptimizableGraph graph;
  std::shared_ptr<VertexPointXYZ> point = std::make_shared<VertexPointXYZ>();
  std::shared_ptr<VertexSE3Expmap> pose = std::make_shared<VertexSE3Expmap>();
  std::shared_ptr<VertexSE3Expmap> anchor = std::make_shared<VertexSE3Expmap>();

  Scene() {
    point->setId(0);
    pose->setId(1);
    anchor->setId(2);
    graph.addVertex(point);
    graph.addVertex(pose);
    graph.addVertex(anchor);
    auto camera =
        std::make_shared<CameraParameters>(1.5, Vector2(0.5, 0.25), 0.1);
    camera->setId(0);
    graph.addParameter(camera);
  }

  //! random estimates, the point is in front of the cameras
  void randomize() {
    const auto pose_estimate = [] {
      return SE3Quat(Quaternion(AngleAxis(0.2, Vector3::Random().normalized())),
                     0.2 * Vector3::Random());
    };
    pose->setEstimate(pose_estimate());
    anchor->setEstimate(pose_estimate());
    point->setEstimate(Vector3::Random() + Vector3(0., 0., 5.));
  }
};
}  // namespace

template <typename EdgeType>
class SBAEvaluate : public ::testing::Test {};

using SBAEvaluateTypes = ::testing::Types<EdgeProjectXYZ2UV, EdgeSE3ProjectXYZ,
                                          EdgeStereoSE3ProjectXYZ>;
TYPED_TEST_SUITE(SBAEvaluate, SBAEvaluateTypes);

TYPED_TEST(SBAEvaluate, Consistent) {
  Scene scene;
  auto e = std::make_shared<TypeParam>();
  e->setVertex(0, scene.point);
  e->setVertex(1, scene.pose);
  if (e->numParameters() > 0) e->setParameterId(0, 0);
  ASSERT_TRUE(scene.graph.addEdge(e));

  for (int k = 0; k < 100; ++k) {
    scene.randomize();
    e->setMeasurement(TypeParam::Measurement::Random());
    expectConsistentEvaluationForFixed(*e, true);
  }
}

TEST(SBA, EvaluateEdgeProjectPSI2UV) {
  Scene scene;
  auto e = std::make_shared<EdgeProjectPSI2UV>();
  e->resize(3);
  e->setVertex(0, scene.point);
  e->setVertex(1, scene.pose);
  e->setVertex(2, scene.anchor);
  e->setParameterId(0, 0);
  ASSERT_TRUE(scene.graph.addEdge(e));

  for (int k = 0; k < 100; ++k) {
    scene.randomize();
    // inverse depth parameterization
    scene.point->setEstimate(Vector3(0.1, -0.2, 0.2) + 0.1 * Vector3::Random());
    e->setMeasurement(Vector2::Random());
    expectConsistentEvaluationForFixed(*e, true);
  }
}

TEST(SBA, EvaluateOnlyPoseEdges) {
  Scene scene;
  auto mono = std::make_shared<EdgeSE3ProjectXYZOnlyPose>();
  mono->setVertex(0, scene.pose);
  auto stereo = std::make_shared<EdgeStereoSE3ProjectXYZOnlyPose>();
  stereo->setVertex(0, scene.pose);
  stereo->bf = 0.2;

  for (int k = 0; k < 100; ++k) {
    scene.randomize();
    mono->Xw = stereo->Xw = scene.point->estimate();
    mono->setMeasurement(Vector2::Random());
    stereo->setMeasurement(Vector3::Random());
    expectConsistentEvaluationForFixed(*mono, true);
    expectConsistentEvaluationForFixed(*stereo, true);
  }
}

TEST(SBA, EvaluateEdgeSE3Expmap) {
  Scene scene;
  auto e = std::make_shared<EdgeSE3Expmap>();
  e->setVertex(0, scene.pose);
  e->setVertex(1, scene.anchor);

  for (int k = 0; k < 100; ++k) {
    scene.randomize();
    e->setMeasurement(SE3Quat(Quaternion::UnitRandom(), Vector3::Random()));
    expectConsistentEvaluationForFixed(*e, true);
  }
}

TEST(SBA, EvaluateEdgeProjectXYZ2UVU) {
  Scene scene;
  auto e = std::make_shared<EdgeProjectXYZ2UVU>();
  e->setVertex(0, scene.point);
  e->setVertex(1, scene.pose);
  e->setParameterId(0, 0);
  ASSERT_TRUE(scene.graph.addEdge(e));
  scene.randomize();
  e->setMeasurement(Vector3::Random());
  expectConsistentEvaluationForFixed(*e, false);
}

namespace {
//! two cameras looking along z and a point in front of them
struct CameraScene {
  std::shared_ptr<VertexPointXYZ> point = std::make_shared<VertexPointXYZ>();
  std::shared_ptr<VertexCam> camera = std::make_shared<VertexCam>();
  std::shared_ptr<VertexCam> camera2 = std::make_shared<VertexCam>();

  void randomize() {
    for (const auto& c : {camera, camera2}) {
      SBACam estimate(
          Quaternion(AngleAxis(0.2, Vector3::Random().normalized())),
          0.2 * Vector3::Random());
      estimate.setKcam(2., 2., 0.5, 0.25, 0.1);
      c->setEstimate(estimate);
    }
    point->setEstimate(Vector3::Random() + Vector3(0., 0., 5.));
  }
};

template <typename EdgeType>
void checkCameraEdge(bool analytic) {
  CameraScene scene;
  auto e = std::make_shared<EdgeType>();
  e->setVertex(0, scene.point);
  e->setVertex(1, scene.camera);
  for (int k = 0; k < 100; ++k) {
    scene.randomize();
    e->setMeasurement(EdgeType::Measurement::Random());
    expectConsistentEvaluationForFixed(*e, analytic);
  }
}
}  // namespace

TEST(SBA, EvaluateCameraEdges) {
  checkCameraEdge<EdgeProjectP2MC>(true);
  checkCameraEdge<EdgeProjectP2SC>(true);
}

TEST(SBA, EvaluateEdgesBetweenCameras) {
  CameraScene scene;
  auto transform = std::make_shared<EdgeSBACam>();
  transform->setVertex(0, scene.camera);
  transform->setVertex(1, scene.camera2);
  auto scale = std::make_shared<EdgeSBAScale>();
  scale->setVertex(0, scene.camera);
  scale->setVertex(1, scene.camera2);
  scene.randomize();
  transform->setMeasurement(SE3Quat());
  scale->setMeasurement(1.);
  expectConsistentEvaluationForFixed(*transform, false);
  expectConsistentEvaluationForFixed(*scale, false);
}
