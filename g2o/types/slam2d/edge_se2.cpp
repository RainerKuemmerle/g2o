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

#include "g2o/types/slam2d/edge_se2.h"

#include <cmath>
#include <string>

#include "g2o/core/eigen_types.h"
#include "g2o/stuff/macros.h"
#include "g2o/stuff/misc.h"
#include "g2o/types/slam2d/se2.h"
#include "g2o/types/slam2d/vertex_se2.h"

#ifdef G2O_HAVE_OPENGL
#include "g2o/stuff/opengl_interface.h"
#include "g2o/stuff/opengl_primitives.h"
#endif

namespace g2o {

void EdgeSE2::initialEstimate(const OptimizableGraph::VertexSet& from,
                              OptimizableGraph::Vertex* /* to */) {
  auto fromEdge = vertexXn<0>();
  auto toEdge = vertexXn<1>();
  if (from.count(fromEdge) > 0)
    toEdge->setEstimate(fromEdge->estimate() * measurement_);
  else
    fromEdge->setEstimate(toEdge->estimate() * inverseMeasurement_);
}

bool EdgeSE2::evaluate(bool withJacobians) {
  const SE2& x1 = vertexXnRaw<0>()->estimate();
  const SE2& x2 = vertexXnRaw<1>()->estimate();
  // sine and cosine of the angle of inverseMeasurement_ * x1^-1
  const double theta =
      inverseMeasurement_.rotation().angle() - x1.rotation().angle();
  const double s = std::sin(theta);
  const double c = std::cos(theta);
  const Vector2 dt = x2.translation() - x1.translation();

  // inverseMeasurement_ * x1^-1 * x2
  const Vector2& z = inverseMeasurement_.translation();
  error_(0) = z.x() + (c * dt.x() - s * dt.y());
  error_(1) = z.y() + (s * dt.x() + c * dt.y());
  error_(2) = normalize_theta(inverseMeasurement_.rotation().angle() +
                              x2.rotation().angle() - x1.rotation().angle());
  if (!withJacobians) return true;

  jacobianOplusXi_ << -c, s, s * dt.x() + c * dt.y(), -s, -c,
      -c * dt.x() + s * dt.y(), 0, 0, -1;
  jacobianOplusXj_ << c, -s, 0, s, c, 0, 0, 0, 1;
  return true;
}

#ifdef G2O_HAVE_OPENGL
// LCOV_EXCL_START
EdgeSE2DrawAction::EdgeSE2DrawAction()
    : DrawAction(typeid(EdgeSE2).name()),
      triangleX_(nullptr),
      triangleY_(nullptr) {}

DrawAction::Parameters* EdgeSE2DrawAction::refreshPropertyPtrs(
    HyperGraphElementAction::Parameters& params_) {
  DrawAction::Parameters* params = DrawAction::refreshPropertyPtrs(params_);
  if (params) {
    triangleX_ = params->makeProperty<FloatProperty>(
        typeName_ + "::GHOST_TRIANGLE_X", .2F);
    triangleY_ = params->makeProperty<FloatProperty>(
        typeName_ + "::GHOST_TRIANGLE_Y", .05F);
  }
  return params;
}

bool EdgeSE2DrawAction::operator()(
    HyperGraph::HyperGraphElement& element,
    HyperGraphElementAction::Parameters& params_) {
  if (typeid(element).name() != typeName_) return false;

  refreshPropertyPtrs(params_);
  if (!previousParams_) return true;

  if (show_ && !show_->value()) return true;

  auto* e = static_cast<EdgeSE2*>(&element);
  auto from = e->vertexXn<0>();
  auto to = e->vertexXn<1>();
  if (!from && !to) return true;
  SE2 fromTransform;
  SE2 toTransform;
  g2o::opengl::push_attrib({opengl::Capability::ENABLE_BIT,
                            opengl::Capability::LIGHTING,
                            opengl::Capability::COLOR_BUFFER_BIT});
  g2o::opengl::disable(opengl::Capability::LIGHTING);
  if (!from) {
    g2o::opengl::color3f(POSE_EDGE_GHOST_COLOR);
    toTransform = to->estimate();
    fromTransform = to->estimate() * e->measurement().inverse();
    // DRAW THE FROM EDGE AS AN ARROW
    g2o::opengl::push_matrix();
    g2o::opengl::translatef(fromTransform.translation().x(),
                            fromTransform.translation().y(), 0.F);
    g2o::opengl::rotatef(RAD2DEG(fromTransform.rotation().angle()), 0.F, 0.F,
                         1.F);
    opengl::drawArrow2D(triangleX_->value(), triangleY_->value(),
                        triangleX_->value() * .3F);
    g2o::opengl::pop_matrix();
  } else if (!to) {
    g2o::opengl::color3f(POSE_EDGE_GHOST_COLOR);
    fromTransform = from->estimate();
    toTransform = from->estimate() * e->measurement();
    // DRAW THE TO EDGE AS AN ARROW
    g2o::opengl::push_matrix();
    g2o::opengl::translatef(toTransform.translation().x(),
                            toTransform.translation().y(), 0.F);
    g2o::opengl::rotatef(RAD2DEG(toTransform.rotation().angle()), 0.F, 0.F,
                         1.F);
    opengl::drawArrow2D(triangleX_->value(), triangleY_->value(),
                        triangleX_->value() * .3F);
    g2o::opengl::pop_matrix();
  } else {
    g2o::opengl::color3f(POSE_EDGE_COLOR);
    fromTransform = from->estimate();
    toTransform = to->estimate();
  }
  g2o::opengl::begin_lines();
  g2o::opengl::vertex3f(fromTransform.translation().x(),
                        fromTransform.translation().y(), 0.F);
  g2o::opengl::vertex3f(toTransform.translation().x(),
                        toTransform.translation().y(), 0.F);
  g2o::opengl::end();
  g2o::opengl::pop_attrib();
  return true;
}
// LCOV_EXCL_STOP
#endif

}  // namespace g2o
