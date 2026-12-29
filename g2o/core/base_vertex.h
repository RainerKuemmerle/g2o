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

#ifndef G2O_BASE_VERTEX_H
#define G2O_BASE_VERTEX_H

#include <cassert>
#include <climits>
#include <cmath>
#include <cstring>
#include <stack>
#include <vector>

#include "Eigen/Cholesky"
#include "Eigen/Core"
#include "Eigen/Dense"

#include "g2o/core/cache.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/optimizable_graph.h"
#include "g2o/core/type_traits.h"

namespace g2o {
#define G2O_VERTEX_DIM ((D == Eigen::Dynamic) ? dimension_ : D)

template <typename Derived, int D, typename T>
class BaseVertex : public OptimizableGraph::Vertex {
 public:
  using EstimateType = T;
  using BackupStackType = std::stack<EstimateType, std::vector<EstimateType>>;

  static const int kDimension =
      D;  ///< dimension of the estimate (minimal) in the manifold space

  using BVector = VectorN<D>;
  using HessianBlockType =
      Eigen::Map<MatrixN<D>, MatrixN<D>::Flags & Eigen::PacketAccessBit
                                 ? Eigen::Aligned
                                 : Eigen::Unaligned>;

  void updateCacheImpl() {}

  void updateCache() {
    if (cacheContainer_) {
      cacheContainer_->setUpdateNeeded();
      cacheContainer_->update();
    }
    derived().updateCacheImpl();
  }

  BaseVertex();
  BaseVertex& operator=(const BaseVertex&) = delete;
  BaseVertex(const BaseVertex&) = delete;

  [[nodiscard]] double* hessianData() const final {
    return const_cast<double*>(hessian_.data());
  }

  void mapHessianMemory(double* d) final;

  int copyB(double* b) const final {
    const int vertexDim = G2O_VERTEX_DIM;
    memcpy(b, b_.data(), vertexDim * sizeof(double));
    return vertexDim;
  }

  [[nodiscard]] double* bData() const final {
    return const_cast<double*>(b_.data());
  }

  void clearQuadraticForm() final { b_.setZero(); }

  bool solveDirect(double lambda = 0) override;

  void oplus(const VectorX::MapType& v) final {
    derived().oplusImpl(v);
    updateCache();
  }

  //! return right hand side b of the constructed linear system
  BVector& b() { return b_; }
  const BVector& b() const { return b_; }
  //! return the hessian block associated with the vertex. Only accessible
  //! while mapped by a solver, i.e., hessianData() is not nullptr
  HessianBlockType& A() { return hessian_; }
  const HessianBlockType& A() const { return hessian_; }

  void push() override { backup_.push(estimate_); }
  void pop() override {
    assert(!backup_.empty());
    estimate_ = backup_.top();
    backup_.pop();
    updateCache();
  }
  void discardTop() override {
    assert(!backup_.empty());
    backup_.pop();
  }
  [[nodiscard]] int stackSize() const override { return backup_.size(); }

  //! return the current estimate of the vertex
  const EstimateType& estimate() const { return estimate_; }
  //! set the estimate for the vertex also calls updateCache()
  void setEstimate(const EstimateType& et) {
    estimate_ = et;
    updateCache();
  }

  bool setEstimateData(const double* est) final {
    if (est == nullptr) return false;
    static_assert(TypeTraits<EstimateType>::kVectorDimension != INT_MIN,
                  "Forgot to implement TypeTrait for your Estimate");
    typename TypeTraits<EstimateType>::VectorType::ConstMapType aux(
        est, DimensionTraits<EstimateType>::dimension(estimate_));
    setEstimate(TypeTraits<EstimateType>::fromVector(aux));
    return true;
  }
  using OptimizableGraph::Vertex::setEstimateData;

  bool getEstimateData(double* est) const final {
    if (est == nullptr) return false;
    static_assert(TypeTraits<EstimateType>::kVectorDimension != INT_MIN,
                  "Forgot to implement TypeTrait for your Estimate");
    TypeTraits<EstimateType>::toData(estimate(), est);
    return true;
  }
  using OptimizableGraph::Vertex::getEstimateData;

  [[nodiscard]] int estimateDimension() const final {
    static_assert(TypeTraits<EstimateType>::kVectorDimension != INT_MIN,
                  "Forgot to implement TypeTrait for your Estimate");
    return DimensionTraits<EstimateType>::dimension(estimate_);
  }

  [[nodiscard]] int estimateDimensionAtCompileTime() const override {
    return TypeTraits<EstimateType>::kVectorDimension;
  }

  bool setMinimalEstimateData(const double* est) final {
    if (est == nullptr) return false;
    static_assert(TypeTraits<EstimateType>::kMinimalVectorDimension != INT_MIN,
                  "Forgot to implement TypeTrait for your Estimate");
    typename TypeTraits<EstimateType>::MinimalVectorType::ConstMapType aux(
        est, DimensionTraits<EstimateType>::minimalDimension(estimate()));
    setEstimate(TypeTraits<EstimateType>::fromMinimalVector(aux));
    return true;
  }
  using OptimizableGraph::Vertex::setMinimalEstimateData;

  bool getMinimalEstimateData(double* est) const final {
    if (est == nullptr) return false;
    static_assert(TypeTraits<EstimateType>::kMinimalVectorDimension != INT_MIN,
                  "Forgot to implement TypeTrait for your Estimate");
    TypeTraits<EstimateType>::toMinimalData(estimate(), est);
    return true;
  }
  using OptimizableGraph::Vertex::getMinimalEstimateData;

  [[nodiscard]] int minimalEstimateDimension() const final {
    static_assert(TypeTraits<EstimateType>::kMinimalVectorDimension != INT_MIN,
                  "Forgot to implement TypeTrait for your Estimate");
    return DimensionTraits<EstimateType>::minimalDimension(estimate_);
  }

 protected:
  Derived& derived() { return *static_cast<Derived*>(this); }
  const Derived& derived() const { return *static_cast<const Derived*>(this); }

  HessianBlockType hessian_;
  BVector b_;
  EstimateType estimate_;
  BackupStackType backup_;
};

/**
 * \brief Templatized BaseVertex
 *
 * Derived: concrete vertex type using CRTP dispatch for oplusImpl.
 * D: minimal dimension of the vertex, e.g., 3 for rotation in 3D. -1 means
 * dynamically assigned at runtime.
 * T: internal type to represent the estimate, e.g., Quaternion for rotation in
 * 3D.
 */
template <typename Derived, int D, typename T>
BaseVertex<Derived, D, T>::BaseVertex()
    : OptimizableGraph::Vertex(), hessian_(nullptr, D, D) {
  dimension_ = D;
  if constexpr (D != Eigen::Dynamic) b_.setZero();
}

template <typename Derived, int D, typename T>
bool BaseVertex<Derived, D, T>::solveDirect(double lambda) {
  if (!hessian_.data()) return false;  // no solver mapped the memory
  const MatrixN<D> tempA =
      (abs(lambda) < 1e-10)
          ? hessian_
          : (hessian_ +
             MatrixN<D>(
                 VectorN<D>::Constant(G2O_VERTEX_DIM, lambda).asDiagonal()))
                .eval();
  Eigen::LLT<MatrixN<D>> cholesky(tempA);
  if (cholesky.info() != Eigen::ComputationInfo::Success) return false;
  BVector dx = cholesky.solve(b_);
  oplus(VectorX::MapType(dx.data(), dx.size()));
  return true;
}

template <typename Derived, int D, typename T>
void BaseVertex<Derived, D, T>::mapHessianMemory(double* d) {
  const int vertexDim = G2O_VERTEX_DIM;
  new (&hessian_) HessianBlockType(d, vertexDim, vertexDim);
}

#undef G2O_VERTEX_DIM

}  // end namespace g2o

#endif
