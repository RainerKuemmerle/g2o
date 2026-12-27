// g2o - General Graph Optimization
// Copyright (C) 2011 R. Kuemmerle, G. Grisetti, W. Burgard
//
// This file is part of g2o.
//
// g2o is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// g2o is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with g2o.  If not, see <http://www.gnu.org/licenses/>.

#include <QVector3D>

#include "gtest/gtest.h"

#include "g2o/apps/g2o_viewer/camera.h"

using g2o::viewer::Camera;
using g2o::viewer::Vec;

namespace {

constexpr float kEps = 1e-4F;

void expectNear(const Vec& actual, const Vec& expected, float eps = kEps) {
  EXPECT_NEAR(actual.x(), expected.x(), eps);
  EXPECT_NEAR(actual.y(), expected.y(), eps);
  EXPECT_NEAR(actual.z(), expected.z(), eps);
}

void expectOrthonormal(const Camera& camera) {
  EXPECT_NEAR(camera.right().length(), 1.F, kEps);
  EXPECT_NEAR(camera.up().length(), 1.F, kEps);
  EXPECT_NEAR(Vec::dotProduct(camera.right(), camera.up()), 0.F, kEps);
  EXPECT_NEAR(Vec::dotProduct(camera.right(), camera.backward()), 0.F, kEps);
  EXPECT_NEAR(Vec::dotProduct(camera.up(), camera.backward()), 0.F, kEps);
}

}  // namespace

TEST(ViewerCamera, DefaultView) {
  const Camera camera;
  expectNear(camera.backward(), Vec(0, 0, 1));
  expectNear(camera.right(), Vec(1, 0, 0));
  expectNear(camera.up(), Vec(0, 1, 0));
}

TEST(ViewerCamera, DirectionOfRotation) {
  Camera yaw;
  yaw.rotateAroundTarget(90.F, 0.F);
  expectNear(yaw.position(), Vec(10, 0, 0));
  expectNear(yaw.up(), Vec(0, 1, 0));

  Camera pitch;
  pitch.rotateAroundTarget(0.F, -90.F);
  expectNear(pitch.position(), Vec(0, 10, 0));
  expectNear(pitch.up(), Vec(0, 0, -1));
}

// The view flipped by 180 degrees when moving across the y-axis
TEST(ViewerCamera, NoFlipAcrossThePoles) {
  Camera camera;
  Vec lastUp = camera.up();
  for (int i = 0; i < 360; ++i) {
    camera.rotateAroundTarget(0.F, -1.F);
    SCOPED_TRACE(i);
    expectNear(camera.right(), Vec(1, 0, 0), 1e-3F);
    EXPECT_GT(Vec::dotProduct(lastUp, camera.up()), 0.99F);
    lastUp = camera.up();
  }
  expectNear(camera.position(), Vec(0, 0, 10), 1e-2F);
  expectNear(camera.up(), Vec(0, 1, 0), 1e-3F);
}

// Yaw at the pole has to move the camera instead of spinning the view
TEST(ViewerCamera, YawAtThePole) {
  Camera camera;
  camera.rotateAroundTarget(0.F, -90.F);
  camera.rotateAroundTarget(90.F, 0.F);
  expectNear(camera.position(), Vec(10, 0, 0));
  expectNear(camera.up(), Vec(0, 0, -1));
}

TEST(ViewerCamera, ManyRotationsKeepTargetAndDistance) {
  Camera camera;
  camera.setTarget(Vec(1, 2, 3));
  camera.setPosition(Vec(4, -5, 6));
  const float distance = camera.distance();
  for (int i = 0; i < 10000; ++i)
    camera.rotateAroundTarget(static_cast<float>(i % 7) - 2.F,
                              static_cast<float>(i % 5) - 3.F);
  expectNear(camera.target(), Vec(1, 2, 3));
  EXPECT_NEAR(camera.distance(), distance, 1e-2F);
  expectOrthonormal(camera);
}

TEST(ViewerCamera, DegenerateUpVector) {
  for (const Vec& position : {Vec(0, 0, 10), Vec(0, 10, 0), Vec(10, 0, 0)}) {
    for (const Vec& up : {Vec(0, 0, 0), position, -position}) {
      Camera camera;
      camera.setPosition(position);
      camera.setUpVector(up);
      expectOrthonormal(camera);
    }
  }
}
