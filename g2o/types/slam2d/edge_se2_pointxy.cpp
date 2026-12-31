// g2o - General Graph Optimization
// Copyright (C) 2011 R. Kuemmerle, G. Grisetti, W. Burgard
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are
// met:
//
// * Redistributions of source code must retain the above copyright notice,
//   this list of conditions and the following disclaimer.
// * Redistributions in binary form must reproduce the above copyright
//   notice, this list of conditions and the following disclaimer in the
//   documentation and/or other materials provided with the distribution.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS
// IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED
// TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A
// PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT
// HOLDER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL,
// SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED
// TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR
// PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF
// LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING
// NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS
// SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.

#include "g2o/types/slam2d/edge_se2_pointxy.h"

#include <cassert>
#include <cmath>
#include <string>
#include <typeinfo>

#include "g2o/config.h"
#include "g2o/types/slam2d/vertex_point_xy.h"
#include "g2o/types/slam2d/vertex_se2.h"

#ifdef G2O_HAVE_OPENGL
#include "g2o/stuff/opengl_interface.h"
#include "g2o/stuff/opengl_primitives.h"
#endif

namespace g2o {

void EdgeSE2PointXY::initialEstimate(const OptimizableGraph::VertexSet& from,
                                     OptimizableGraph::Vertex* to) {
  assert(from.size() == 1 && from.count(vertices_[0]) == 1 &&
         "Can not initialize VertexSE2 position by VertexPointXY");

  auto vi = vertexXn<0>();
  auto vj = vertexXn<1>();
  if (from.count(vi) > 0 && to == vj.get()) {
    vj->setEstimate(vi->estimate() * measurement_);
  }
}

bool EdgeSE2PointXY::evaluate(bool withJacobians) {
  const SE2& x1 = vertexXnRaw<0>()->estimate();
  const double theta = x1.rotation().angle();
  const double s = std::sin(theta);
  const double c = std::cos(theta);
  const Vector2 dt = vertexXnRaw<1>()->estimate() - x1.translation();

  // x1^-1 * point - measurement_
  error_(0) = c * dt.x() + s * dt.y() - measurement_(0);
  error_(1) = -s * dt.x() + c * dt.y() - measurement_(1);
  if (!withJacobians) return true;

  jacobianOplusXi_ << -c, -s, c * dt.y() - s * dt.x(), s, -c,
      -s * dt.y() - c * dt.x();
  jacobianOplusXj_ << c, s, -s, c;
  return true;
}

#ifdef G2O_HAVE_OPENGL
// LCOV_EXCL_START
EdgeSE2PointXYDrawAction::EdgeSE2PointXYDrawAction()
    : DrawAction(typeid(EdgeSE2PointXY).name()) {}

bool EdgeSE2PointXYDrawAction::operator()(
    HyperGraph::HyperGraphElement& element,
    HyperGraphElementAction::Parameters& params_) {
  if (typeid(element).name() != typeName_) return false;

  refreshPropertyPtrs(params_);
  if (!previousParams_) return true;

  if (show_ && !show_->value()) return true;

  auto* e = static_cast<EdgeSE2PointXY*>(&element);
  auto fromEdge = e->vertexXn<0>();
  auto toEdge = e->vertexXn<1>();
  if (!fromEdge) return true;
  Vector2 p = e->measurement();
  g2o::opengl::push_attrib({opengl::Capability::ENABLE_BIT,
                            opengl::Capability::LIGHTING,
                            opengl::Capability::COLOR_BUFFER_BIT});
  g2o::opengl::disable(opengl::Capability::LIGHTING);
  if (!toEdge) {
    p = fromEdge->estimate() * p;
    g2o::opengl::color3f(LANDMARK_EDGE_GHOST_COLOR);
    g2o::opengl::push_attrib(opengl::Capability::POINT_BIT);
    g2o::opengl::point_size(3);
    g2o::opengl::begin_points();
    g2o::opengl::vertex3f(static_cast<float>(p.x()), static_cast<float>(p.y()),
                          0.F);
    g2o::opengl::end();
    g2o::opengl::pop_attrib();
  } else {
    p = toEdge->estimate();
    g2o::opengl::color3f(LANDMARK_EDGE_COLOR);
  }
  g2o::opengl::begin_lines();
  g2o::opengl::vertex3f(
      static_cast<float>(fromEdge->estimate().translation().x()),
      static_cast<float>(fromEdge->estimate().translation().y()), 0.F);
  g2o::opengl::vertex3f(static_cast<float>(p.x()), static_cast<float>(p.y()),
                        0.F);
  g2o::opengl::end();
  g2o::opengl::pop_attrib();
  return true;
}
// LCOV_EXCL_STOP
#endif

}  // namespace g2o
