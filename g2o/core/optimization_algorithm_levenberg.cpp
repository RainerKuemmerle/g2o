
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

#include "g2o/core/optimization_algorithm_levenberg.h"

#include <algorithm>
#include <cassert>
#include <cmath>
#include <cstddef>
#include <iostream>
#include <limits>
#include <string>
#include <utility>

#include "Eigen/Core"

#include "g2o/core/batch_stats.h"
#include "g2o/core/eigen_types.h"
#include "g2o/core/optimization_algorithm.h"
#include "g2o/core/optimization_algorithm_with_hessian.h"
#include "g2o/core/solver.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/stuff/logger.h"
#include "g2o/stuff/macros.h"
#include "g2o/stuff/timeutil.h"

namespace g2o {

namespace {
// the values of Ceres
constexpr double kDiagonalLambdaInit = 1e-4;
constexpr double kMinDiagonal = 1e-6;
constexpr double kMaxDiagonal = 1e32;
}  // namespace

std::ostream& operator<<(std::ostream& os, Damping damping) {
  return os << (damping == Damping::kDiagonal ? "diagonal" : "identity");
}

std::istream& operator>>(std::istream& is, Damping& damping) {
  std::string name;
  is >> name;
  if (name == "identity")
    damping = Damping::kIdentity;
  else if (name == "diagonal")
    damping = Damping::kDiagonal;
  else {
    // PropertyMap ignores the state of the stream, hence tell the user
    G2O_WARN("Unknown damping '{}', expected identity or diagonal", name);
    is.setstate(std::ios::failbit);
  }
  return is;
}

OptimizationAlgorithmLevenberg::OptimizationAlgorithmLevenberg(
    std::unique_ptr<Solver> solver)
    : OptimizationAlgorithmWithHessian(*solver),
      maxTrialsAfterFailure_(properties_.makeProperty<Property<int> >(
          "maxTrialsAfterFailure", 10)),
      userLambdaInit_(
          properties_.makeProperty<Property<double> >("initialLambda", 0.)),
      damping_(properties_.makeProperty<Property<Damping> >(
          "damping", Damping::kIdentity)),
      m_solver_{std::move(solver)} {}

OptimizationAlgorithm::SolverResult OptimizationAlgorithmLevenberg::solve(
    int iteration, bool online) {
  assert(optimizer_ && "optimizer_ not set");
  assert(solver_.optimizer() == optimizer_ &&
         "underlying linear solver operates on different graph");

  if (iteration == 0 &&
      !online) {  // built up the CCS structure, here due to easy time measure
    const bool ok = solver_.buildStructure();
    if (!ok) {
      G2O_WARN("Failure while building CCS structure");
      return OptimizationAlgorithm::kFail;
    }
  }

  double t = get_monotonic_time();
  optimizer_->computeActiveErrors();
  G2OBatchStatistics* globalStats = G2OBatchStatistics::globalStats();
  if (globalStats) {
    globalStats->timeResiduals += get_monotonic_time() - t;
    t = get_monotonic_time();
  }

  double currentChi = optimizer_->activeRobustChi2();

  solver_.buildSystem();
  if (globalStats) {
    globalStats->timeQuadraticForm += get_monotonic_time() - t;
  }
  // damping cannot repair NaN, keep the current estimate
  if (std::isnan(currentChi) ||
      !VectorX::ConstMapType(solver_.b(), solver_.vectorSize()).allFinite())
    return kFail;

  const bool diagonalDamping = damping_->value() == Damping::kDiagonal;
  if (diagonalDamping) {
    if (iteration == 0) {
      // adding zero only asks whether the solver is able to do it
      dampingAdd_.assign(solver_.vectorSize(), 0.);
      if (!solver_.addToDiagonal(dampingAdd_.data())) {
        G2O_ERROR("The solver does not support diagonal damping");
        return OptimizationAlgorithm::kFail;
      }
    }
    // the system may have grown, e.g., in online mode
    updateDampingDiagonal(iteration == 0 ||
                          dampingScale_.size() != solver_.vectorSize());
  } else {
    dampingScale_.clear();
  }

  // core part of the Levenbarg algorithm
  if (iteration == 0) {
    currentLambda_ = computeLambdaInit();
    ni_ = 2;
  }

  double rho = 0;
  int& qmax = levenbergIterations_;
  qmax = 0;
  do {
    optimizer_->push();
    if (globalStats) {
      globalStats->levenbergIterations++;
      t = get_monotonic_time();
    }
    // update the diagonal of the system matrix
    if (diagonalDamping) {
      for (size_t j = 0; j < dampingDiagonal_.size(); ++j)
        dampingAdd_[j] = currentLambda_ * dampingDiagonal_[j];
      solver_.addToDiagonal(dampingAdd_.data(), true);
    } else {
      solver_.setLambda(currentLambda_, true);
    }
    const bool ok2 = solver_.solve();
    if (globalStats) {
      globalStats->timeLinearSolution += get_monotonic_time() - t;
      t = get_monotonic_time();
    }
    if (ok2) optimizer_->update(solver_.x());
    if (globalStats) {
      globalStats->timeUpdate += get_monotonic_time() - t;
    }

    // restore the diagonal
    solver_.restoreDiagonal();

    if (globalStats) t = get_monotonic_time();
    optimizer_->computeActiveErrors();
    if (globalStats) globalStats->timeResiduals += get_monotonic_time() - t;
    const double tempChi = ok2 ? optimizer_->activeRobustChi2()
                               : std::numeric_limits<double>::max();

    rho = (currentChi - tempChi);
    double scale =
        ok2 ? computeScale() + 1e-3 : 1;  // make sure it's non-zero :)
    rho /= scale;

    if (rho > 0 && std::isfinite(tempChi) && ok2) {  // last step was good
      double alpha = 1. - pow((2. * rho) - 1, 3);
      // crop lambda between minimum and maximum factors
      alpha = (std::min)(alpha, goodStepUpperScale_);
      const double scaleFactor = (std::max)(goodStepLowerScale_, alpha);
      currentLambda_ *= scaleFactor;
      ni_ = 2;
      currentChi = tempChi;
      optimizer_->discardTop();
    } else {
      currentLambda_ *= ni_;
      ni_ *= 2;
      optimizer_->pop();  // restore the last state before trying to optimize
      if (!std::isfinite(currentLambda_)) break;
    }
    qmax++;
  } while (!(rho >= 0) && qmax < maxTrialsAfterFailure_->value() &&
           !optimizer_->terminate());

  if (qmax == maxTrialsAfterFailure_->value() || rho == 0 ||
      !std::isfinite(currentLambda_))
    return kTerminate;
  return kOk;
}

double OptimizationAlgorithmLevenberg::computeLambdaInit() const {
  if (userLambdaInit_->value() > 0) return userLambdaInit_->value();
  if (damping_->value() == Damping::kDiagonal) return kDiagonalLambdaInit;
  double maxDiagonal = 0;
  for (auto* v : optimizer_->indexMapping()) {
    assert(v);
    MatrixN<Eigen::Dynamic>::MapType hessian = v->hessianMap();
    maxDiagonal =
        std::max(hessian.diagonal().cwiseAbs().maxCoeff(), maxDiagonal);
  }
  return tau_ * maxDiagonal;
}

void OptimizationAlgorithmLevenberg::updateDampingDiagonal(bool reset) {
  const size_t size = solver_.vectorSize();
  dampingScale_.resize(size);
  dampingDiagonal_.resize(size);
  dampingAdd_.resize(size);
  // x and b are ordered as the index mapping, poses before landmarks
  size_t j = 0;
  for (auto* v : optimizer_->indexMapping()) {
    assert(v);
    MatrixN<Eigen::Dynamic>::MapType hessian = v->hessianMap();
    for (int i = 0; i < hessian.rows(); ++i, ++j) {
      assert(j < size);
      const double h = hessian(i, i);
      if (reset) {
        // Ceres scales the columns of J by 1 / (1 + norm), we express its
        // clamping of the scaled diagonal in unscaled variables
        const double norm = 1. + std::sqrt(std::max(h, 0.));
        dampingScale_[j] = norm * norm;
      }
      dampingDiagonal_[j] = std::clamp(h, kMinDiagonal * dampingScale_[j],
                                       kMaxDiagonal * dampingScale_[j]);
    }
  }
}

double OptimizationAlgorithmLevenberg::computeScale() const {
  double scale = 0;
  if (damping_->value() == Damping::kDiagonal) {
    for (size_t j = 0; j < solver_.vectorSize(); j++) {
      scale += solver_.x()[j] *
               (currentLambda_ * dampingDiagonal_[j] * solver_.x()[j] +
                solver_.b()[j]);
    }
    return scale;
  }
  for (size_t j = 0; j < solver_.vectorSize(); j++) {
    scale +=
        solver_.x()[j] * (currentLambda_ * solver_.x()[j] + solver_.b()[j]);
  }
  return scale;
}

void OptimizationAlgorithmLevenberg::setMaxTrialsAfterFailure(int max_trials) {
  maxTrialsAfterFailure_->setValue(max_trials);
}

void OptimizationAlgorithmLevenberg::setUserLambdaInit(double lambda) {
  userLambdaInit_->setValue(lambda);
}

void OptimizationAlgorithmLevenberg::setDamping(Damping damping) {
  damping_->setValue(damping);
}

void OptimizationAlgorithmLevenberg::printVerbose(std::ostream& os) const {
  os << "\t schur= " << solver_.schur()
     << "\t lambda= " << FIXED(currentLambda_)
     << "\t levenbergIter= " << levenbergIterations_;
}

}  // namespace g2o
