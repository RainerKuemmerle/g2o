// g2o - General Graph Optimization
// Copyright (C) 2011 Kurt Konolige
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

#include "g2o/types/sba/vertex_cam.h"

#include "Eigen/Core"

#include "g2o/types/sba/sbacam.h"

namespace g2o {

void VertexCam::setEstimate(const SBACam& cam) {
  BaseVertex<VertexCam, 6, SBACam>::setEstimate(cam);
  estimate_.setTransform();
  estimate_.setProjection();
  estimate_.setDr();
}

void VertexCam::oplusImpl(const VectorX::MapType& update) {
  estimate_.update(update.head<kDimension>());
  estimate_.setTransform();
  estimate_.setProjection();
  estimate_.setDr();
}

std::vector<double> VertexCam::additionalValues() const {
  const Matrix3& K = estimate().Kcam;
  return {K(0, 0), K(1, 1), K(0, 2), K(1, 2), estimate().baseline};
}

bool VertexCam::setAdditionalValues(const std::vector<double>& values) {
  if (values.size() != 5) return false;
  SBACam cam = estimate();
  cam.setKcam(values[0], values[1], values[2], values[3], values[4]);
  setEstimate(cam);
  return true;
}

}  // namespace g2o
