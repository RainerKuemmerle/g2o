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

#ifndef G2O_ISOMETRY3D_GRADIENTS_H_
#define G2O_ISOMETRY3D_GRADIENTS_H_

#include "Eigen/Core"

#include "g2o/types/slam3d/dquat2mat.h"
#include "g2o/types/slam3d/isometry3d_mappings.h"

namespace g2o::internal {

// forward declaration
/* void G2O_TYPES_SLAM3D_API compute_dq_dR (Eigen::Matrix<double, 3 , 9,
 * Eigen::ColMajor>&  dq_dR , const double&  r11 , const double&  r21 ,
 * const double&  r31 , const double&  r12 , const double&  r22 , const
 * double&  r32 , const double&  r13 , const double&  r23 , const
 * double&  r33 );  */

template <typename Derived, typename DerivedOther, bool Transposed = false>
inline void skew(Eigen::MatrixBase<Derived>& s,
                 const Eigen::MatrixBase<DerivedOther>& v) {
  const double x = 2 * v(0);
  const double y = 2 * v(1);
  const double z = 2 * v(2);
  if (Transposed)
    s << 0., -z, y, z, 0, -x, -y, x, 0;
  else
    s << 0., z, -y, -z, 0, x, y, -x, 0;
}

template <typename Derived, typename DerivedOther>
inline void skewT(Eigen::MatrixBase<Derived>& s,
                  const Eigen::MatrixBase<DerivedOther>& v) {
  skew<Derived, DerivedOther, true>(s, v);
}

template <typename Derived, typename DerivedOther, bool Transposed = false>
void skew(Eigen::MatrixBase<Derived>& Sx, Eigen::MatrixBase<Derived>& Sy,
          Eigen::MatrixBase<Derived>& Sz,
          const Eigen::MatrixBase<DerivedOther>& R) {
  const double r11 = 2 * R(0, 0);
  const double r12 = 2 * R(0, 1);
  const double r13 = 2 * R(0, 2);
  const double r21 = 2 * R(1, 0);
  const double r22 = 2 * R(1, 1);
  const double r23 = 2 * R(1, 2);
  const double r31 = 2 * R(2, 0);
  const double r32 = 2 * R(2, 1);
  const double r33 = 2 * R(2, 2);
  if (Transposed) {
    Sx << 0, 0, 0, r31, r32, r33, -r21, -r22, -r23;
    Sy << -r31, -r32, -r33, 0, 0, 0, r11, r12, r13;
    Sz << r21, r22, r23, -r11, -r12, -r13, 0, 0, 0;
  } else {
    Sx << 0, 0, 0, -r31, -r32, -r33, r21, r22, r23;
    Sy << r31, r32, r33, 0, 0, 0, -r11, -r12, -r13;
    Sz << -r21, -r22, -r23, r11, r12, r13, 0, 0, 0;
  }
}

template <typename Derived, typename DerivedOther>
inline void skewT(Eigen::MatrixBase<Derived>& Sx,
                  Eigen::MatrixBase<Derived>& Sy,
                  Eigen::MatrixBase<Derived>& Sz,
                  const Eigen::MatrixBase<DerivedOther>& R) {
  skew<Derived, DerivedOther, true>(Sx, Sy, Sz, R);
}

/**
 * Derivative of the vector part of the quaternion of Re * dR with respect to
 * the vector part of the quaternion dq of dR: w I + [v]_x, with q = (w, v)
 * being the quaternion of Re as used by the error function, i.e., w >= 0.
 */
inline Matrix3 quaternionVectorJacobian(const Quaternion& q) {
  Matrix3 J;
  J << q.w(), -q.z(), q.y(), q.z(), q.w(), -q.x(), -q.y(), q.x(), q.w();
  return J;
}

/**
 * The error vector of the transformation E as given by toVectorMQT(), along
 * with the derivative of its rotational part, see quaternionVectorJacobian().
 */
inline Matrix3 errorVectorAndRotationJacobian(Vector6& error,
                                              const Isometry3& E) {
  Quaternion q(extractRotation(E));
  normalize(q);
  error.head<3>() = E.translation();
  error.tail<3>() = q.coeffs().head<3>();
  return quaternionVectorJacobian(q);
}

//! R * [a]_x without evaluating the zeros of [a]_x
template <typename Derived>
inline Matrix3 timesSkew(const Eigen::MatrixBase<Derived>& R,
                         const Vector3& a) {
  Matrix3 result;
  result.col(0) = R.col(1) * a.z() - R.col(2) * a.y();
  result.col(1) = R.col(2) * a.x() - R.col(0) * a.z();
  result.col(2) = R.col(0) * a.y() - R.col(1) * a.x();
  return result;
}

/**
 * Error vector and Jacobians of an edge between two poses with offsets.
 * Zinv is the inverse of the measurement.
 */
template <typename Derived>
void computeEdgeSE3Gradient(Vector6& error,
                            Eigen::MatrixBase<Derived> const& JiConstRef,
                            Eigen::MatrixBase<Derived> const& JjConstRef,
                            const Isometry3& Zinv, const Isometry3& Xi,
                            const Isometry3& Xj, const Isometry3& Pi,
                            const Isometry3& Pj) {
  auto& Ji = const_cast<Eigen::MatrixBase<Derived>&>(JiConstRef);
  auto& Jj = const_cast<Eigen::MatrixBase<Derived>&>(JjConstRef);
  Ji.derived().resize(6, 6);
  Jj.derived().resize(6, 6);
  // compute the error at the linearization point
  const Isometry3 A = Zinv * Pi.inverse();
  const Isometry3 B = Xi.inverse() * Xj;
  const Isometry3& C = Pj;

  const Isometry3 AB = A * B;
  const Isometry3 BC = B * C;
  const Isometry3 E = AB * C;

  Isometry3::ConstLinearPart Ra = extractRotation(A);
  Isometry3::ConstLinearPart Rc = extractRotation(C);
  Isometry3::ConstLinearPart Rab = extractRotation(AB);
  const Matrix3 G = errorVectorAndRotationJacobian(error, E);

  Ji.setZero();
  Jj.setZero();

  // dte/dti
  Ji.template block<3, 3>(0, 0) = -Ra;

  // dte/dtj
  Jj.template block<3, 3>(0, 0) = Rab;

  // dte/dqi = 2 Ra [tbc]_x
  Ji.template block<3, 3>(0, 3) = timesSkew(Ra, 2 * BC.translation());

  // dte/dqj = -2 Rab [tc]_x
  Jj.template block<3, 3>(0, 3) = timesSkew(Rab, -2 * C.translation());

  // dre/dqi = -G^T Ra
  Ji.template block<3, 3>(3, 3).noalias() = -G.transpose() * Ra;

  // dre/dqj = G Rc^T
  Jj.template block<3, 3>(3, 3).noalias() = G * Rc.transpose();
}

/**
 * Error vector and Jacobians of an edge between two poses. Zinv is the inverse
 * of the measurement.
 */
template <typename Derived>
void computeEdgeSE3Gradient(Vector6& error,
                            Eigen::MatrixBase<Derived> const& JiConstRef,
                            Eigen::MatrixBase<Derived> const& JjConstRef,
                            const Isometry3& Zinv, const Isometry3& Xi,
                            const Isometry3& Xj) {
  auto& Ji = const_cast<Eigen::MatrixBase<Derived>&>(JiConstRef);
  auto& Jj = const_cast<Eigen::MatrixBase<Derived>&>(JjConstRef);
  Ji.derived().resize(6, 6);
  Jj.derived().resize(6, 6);
  // compute the error at the linearization point
  const Isometry3& A = Zinv;
  const Isometry3 B = Xi.inverse() * Xj;

  const Isometry3 E = A * B;

  Isometry3::ConstLinearPart Re = extractRotation(E);
  Isometry3::ConstLinearPart Ra = extractRotation(A);
  const Matrix3 G = errorVectorAndRotationJacobian(error, E);

  Ji.setZero();
  Jj.setZero();

  // dte/dti
  Ji.template block<3, 3>(0, 0) = -Ra;

  // dte/dtj
  Jj.template block<3, 3>(0, 0) = Re;

  // dte/dqi = 2 Ra [tb]_x
  Ji.template block<3, 3>(0, 3) = timesSkew(Ra, 2 * B.translation());

  // dte/dqj: this is zero

  // dre/dqi = -G^T Ra
  Ji.template block<3, 3>(3, 3).noalias() = -G.transpose() * Ra;

  // dre/dqj = G
  Jj.template block<3, 3>(3, 3) = G;
}

/**
 * Error vector and Jacobian of a prior. Zinv is the inverse of the measurement.
 */
template <typename Derived>
void computeEdgeSE3PriorGradient(Vector6& error,
                                 const Eigen::MatrixBase<Derived>& JConstRef,
                                 const Isometry3& Zinv, const Isometry3& X,
                                 const Isometry3& P = Isometry3::Identity()) {
  auto& J = const_cast<Eigen::MatrixBase<Derived>&>(JConstRef);
  J.derived().resize(6, 6);
  // compute the error at the linearization point
  const Isometry3 A = Zinv * X;
  const Isometry3& B = P;
  Isometry3::ConstLinearPart Ra = extractRotation(A);
  Isometry3::ConstLinearPart Rb = extractRotation(B);
  Isometry3::ConstTranslationPart tb = B.translation();
  const Isometry3 E = A * B;
  const Matrix3 G = errorVectorAndRotationJacobian(error, E);

  J.setZero();

  // dte/dt
  J.template block<3, 3>(0, 0) = Ra;

  // dte/dq = -2 Ra [tb]_x
  J.template block<3, 3>(0, 3) = timesSkew(Ra, -2 * tb);

  // dre/dt =0

  // dre/dq = G Rb^T
  J.template block<3, 3>(3, 3).noalias() = G * Rb.transpose();
}

}  // namespace g2o::internal
#endif
