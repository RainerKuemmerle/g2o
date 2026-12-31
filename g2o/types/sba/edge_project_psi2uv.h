// g2o - General Graph Optimization
// Copyright (C) 2011 H. Strasdat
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

#ifndef G2O_SBA_EDGEPROJECTPSI2UV_H
#define G2O_SBA_EDGEPROJECTPSI2UV_H

#include <memory>

#include "g2o/core/base_fixed_sized_edge.h"
#include "g2o/core/eigen_types.h"
#include "g2o/types/sba/g2o_types_sba_api.h"
#include "g2o/types/sba/parameter_cameraparameters.h"
#include "g2o/types/sba/vertex_se3_expmap.h"
#include "g2o/types/slam3d/se3quat.h"
#include "g2o/types/slam3d/vertex_pointxyz.h"

namespace g2o {
class CameraParameters;
class VertexPointXYZ;
class VertexSE3Expmap;

class G2O_TYPES_SBA_API EdgeProjectPSI2UV
    : public g2o::BaseFixedSizedEdge<2, Vector2, VertexPointXYZ,
                                     VertexSE3Expmap, VertexSE3Expmap> {
 public:
  EdgeProjectPSI2UV();

  bool evaluate(bool withJacobians) override;

 protected:
  std::shared_ptr<CameraParameters> cam_;

 private:
  //! transformation from the anchor to the observing camera
  [[nodiscard]] SE3Quat anchorToCamera() const;
};

}  // namespace g2o

#endif
