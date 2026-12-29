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

#ifndef G2O_TYPES_ICP
#define G2O_TYPES_ICP

#include "g2o/core/eigen_types.h"
#include "g2o/types/slam3d/vertex_pointxyz.h"
#include "g2o/types/slam3d/vertex_se3.h"

#define GICP_ANALYTIC_JACOBIANS
// #define SCAM_ANALYTIC_JACOBIANS

#include "Eigen/Core"
#include "Eigen/Geometry"

#include "g2o/core/base_binary_edge.h"
#include "g2o/core/base_vertex.h"
#include "g2o/types/icp/edge_gicp.h"
#include "g2o/types/icp/g2o_types_icp_api.h"
#include "g2o/types/slam3d/type_traits_isometry3.h"  // IWYU pragma: keep

namespace g2o {

/**
 * \brief 3D rigid constraint between two poses
 *    3 values for position wrt frame
 *    3 values for normal wrt frame, not used here
 * The first two args are the measurement type, the last one the type of the
 * connected poses.
 */
template <typename VertexType>
class BaseEdgeVVGicp
    : public BaseBinaryEdge<3, EdgeGICP, VertexType, VertexType> {
 public:
  // switch to go between point-plane and plane-plane
  bool pl_pl = false;
  Matrix3 cov0, cov1;

  // return the error estimate as a 3-vector
  void computeError() override;

  // try analytic jacobians
#ifdef GICP_ANALYTIC_JACOBIANS
  void linearizeOplus() override;
#endif

 protected:
  // global derivative matrices
  static const Matrix3 kDRidx;
  static const Matrix3 kDRidy;
  static const Matrix3 kDRidz;  // differential quat matrices
};

template <typename VertexType>
const Matrix3 BaseEdgeVVGicp<VertexType>::kDRidx =
    (Matrix3() << 0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.0, -2.0, 0.0)
        .finished();  // differential quat matrices
template <typename VertexType>
const Matrix3 BaseEdgeVVGicp<VertexType>::kDRidy =
    (Matrix3() << 0.0, 0.0, -2.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0)
        .finished();  // differential quat matrices
template <typename VertexType>
const Matrix3 BaseEdgeVVGicp<VertexType>::kDRidz =
    (Matrix3() << 0.0, 2.0, 0.0, -2.0, 0.0, 0.0, 0.0, 0.0, 0.0)
        .finished();  // differential quat matrices

// return the error estimate as a 3-vector
template <typename VertexType>
void BaseEdgeVVGicp<VertexType>::computeError() {
  // from <ViewPoint> to <Point>
  const VertexType* vp0 = this->template vertexXnRaw<0>();
  const VertexType* vp1 = this->template vertexXnRaw<1>();

  // get vp1 point into vp0 frame
  // could be more efficient if we computed this transform just once
  Vector3 p1;

  p1 = vp1->estimate() * this->measurement().pos1;
  p1 = vp0->estimate().inverse() * p1;

  // get their difference
  // this is simple Euclidean distance, for now
  this->error_ = p1 - this->measurement().pos0;

  if (!pl_pl) return;

  // re-define the information matrix
  // topLeftCorner<3,3>() is the rotation()
  const Matrix3 transform = (vp0->estimate().inverse() * vp1->estimate())
                                .matrix()
                                .template topLeftCorner<3, 3>();
  this->information() =
      (cov0 + transform * cov1 * transform.transpose()).inverse();
}

// Jacobian
// [ -R0'*R1 | R0 * dRdx/ddx * 0p1 ]
// [  R0'*R1 | R0 * dR'dx/ddx * 0p1 ]

#ifdef GICP_ANALYTIC_JACOBIANS

// jacobian defined as:
//    f(T0,T1) =  dR0.inv() * T0.inv() * (T1 * dR1 * p1 + dt1) - dt0
//    df/dx0 = [-I, d[dR0.inv()]/dq0 * T01 * p1]
//    df/dx1 = [R0, T01 * d[dR1]/dq1 * p1]
template <typename VertexType>
void BaseEdgeVVGicp<VertexType>::linearizeOplus() {
  VertexType* vp0 = this->template vertexXnRaw<0>();
  VertexType* vp1 = this->template vertexXnRaw<1>();

  // topLeftCorner<3,3>() is the rotation matrix
  const Vector3& p1 = this->measurement().pos1;

  // this could be more efficient
  if (!vp0->fixed()) {
    const Vector3 p1t = vp0->estimate().inverse() * vp1->estimate() * p1;
    this->jacobianOplusXi_.template block<3, 3>(0, 0) = -Matrix3::Identity();
    this->jacobianOplusXi_.template block<3, 1>(0, 3) = kDRidx * p1t;
    this->jacobianOplusXi_.template block<3, 1>(0, 4) = kDRidy * p1t;
    this->jacobianOplusXi_.template block<3, 1>(0, 5) = kDRidz * p1t;
  }

  if (!vp1->fixed()) {
    const Matrix3 R0T =
        vp0->estimate().matrix().template topLeftCorner<3, 3>().transpose() *
        vp1->estimate().matrix().template topLeftCorner<3, 3>();
    this->jacobianOplusXj_.template block<3, 3>(0, 0) = R0T;
    this->jacobianOplusXj_.template block<3, 1>(0, 3) =
        R0T * kDRidx.transpose() * p1;
    this->jacobianOplusXj_.template block<3, 1>(0, 4) =
        R0T * kDRidy.transpose() * p1;
    this->jacobianOplusXj_.template block<3, 1>(0, 5) =
        R0T * kDRidz.transpose() * p1;
  }
}
#endif

//! GICP between two VertexSE3
class G2O_TYPES_ICP_API EdgeVVGicp : public BaseEdgeVVGicp<VertexSE3> {};

/**
 * \brief Stereo camera vertex, a 3D pose parameterized as VertexSE3.
 * Note that we use the actual pose of the vertex as its parameterization,
 * rather than the transform from RW to camera coords. Uses static vars for
 * camera params, so there is a single camera setup.
 */
class G2O_TYPES_ICP_API VertexSCam
    : public BaseVertex<VertexSCam, 6, Isometry3> {
 public:
  VertexSCam();

  //! update the pose as VertexSE3 does
  void oplusImpl(const VectorX::MapType& update);
  //! reset aux transforms whenever the estimate changes
  void updateCacheImpl() { setAll(); }

  // camera matrix and stereo baseline
  static Matrix3 kcam_;
  static double baseline_;

  // transformations
  Eigen::Matrix<double, 3, 4, Eigen::ColMajor>
      w2n;  // transform from world to node coordinates
  Eigen::Matrix<double, 3, 4, Eigen::ColMajor>
      w2i;  // transform from world to image coordinates

  // Derivatives of the rotation matrix transpose wrt quaternion xyz, used for
  // calculating Jacobian wrt pose of a projection.
  Matrix3 dRdx, dRdy, dRdz;

  // transforms
  static void transformW2F(Eigen::Matrix<double, 3, 4, Eigen::ColMajor>& m,
                           const Vector3& trans, const Quaternion& qrot);

  static void transformF2W(Eigen::Matrix<double, 3, 4, Eigen::ColMajor>& m,
                           const Vector3& trans, const Quaternion& qrot);

  // set up camera matrix
  static void setKcam(double fx, double fy, double cx, double cy, double tx);

  // set transform from world to cam coords
  void setTransform();

  // Set up world-to-image projection matrix (w2i), assumes camera parameters
  // are filled.
  void setProjection();

  // sets angle derivatives
  void setDr();

  // set all aux transforms
  void setAll();

  // calculate stereo projection
  void mapPoint(Vector3& res, const Vector3& pt3) const;

 protected:
  static const Matrix3 kDRidx;
  static const Matrix3 kDRidy;
  static const Matrix3 kDRidz;

  int numOplusCalls_ = 0;  ///< triggers orthogonalization of the rotation
};

//! GICP between two VertexSCam
class G2O_TYPES_ICP_API EdgeVVGicpSCam : public BaseEdgeVVGicp<VertexSCam> {};

/**
 * \brief Point vertex, XYZ, is in types_sba
 */

// stereo projection
// first two args are the measurement type, second two the connection classes
class G2O_TYPES_ICP_API EdgeXyzVsc
    : public BaseBinaryEdge<3, Vector3, VertexPointXYZ, VertexSCam> {
 public:
  // return the error estimate as a 3-vector
  void computeError() override;

#ifdef SCAM_ANALYTIC_JACOBIANS
  // jacobian
  virtual void linearizeOplus();
#endif
};

}  // namespace g2o

#endif  // TYPES_ICP
