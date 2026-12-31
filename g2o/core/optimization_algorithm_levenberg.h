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

#ifndef G2O_SOLVER_LEVENBERG_H
#define G2O_SOLVER_LEVENBERG_H

#include <iosfwd>
#include <memory>
#include <vector>

#include "g2o/core/g2o_core_api.h"
#include "g2o/core/optimization_algorithm_with_hessian.h"
#include "g2o/core/solver.h"
#include "g2o/stuff/misc.h"
#include "g2o/stuff/property.h"

namespace g2o {

//! how Levenberg-Marquardt damps the diagonal of the system
enum class Damping {
  kIdentity,  ///< (H + lambda I) dx = b
  kDiagonal   ///< (H + lambda diag(D)) dx = b, D per variable (Marquardt)
};

//! writes "identity" or "diagonal"
G2O_CORE_API std::ostream& operator<<(std::ostream& os, Damping damping);
//! reads "identity" or "diagonal", otherwise sets failbit and keeps the value
G2O_CORE_API std::istream& operator>>(std::istream& is, Damping& damping);

/**
 * \brief Implementation of the Levenberg Algorithm
 *
 * Two kinds of damping are available, see setDamping(). Both can also be chosen
 * with the property "damping" being "identity" or "diagonal".
 *
 * Damping::kIdentity (default) adds the same lambda to every variable. It
 * starts with lambda = 1e-7 times the largest entry on the diagonal of H. A
 * large value acts as a safety net for poor initial estimates.
 *
 * Damping::kDiagonal follows Ceres: every variable is damped in proportion to
 * its own entry H_ii, D_i = clamp(H_ii, 1e-6 s_i, 1e32 s_i) with
 * s_i = (1 + sqrt(H_ii at the first iteration))^2, starting with lambda = 1e-4.
 * Consider it if the diagonal of H spans many orders of magnitude, e.g., few
 * edges with a huge information or mixed units, which makes kIdentity take tiny
 * steps. It damps poorly observed variables only little, hence it can be less
 * robust in the presence of outliers or poor initial estimates.
 */
class G2O_CORE_API OptimizationAlgorithmLevenberg
    : public OptimizationAlgorithmWithHessian {
 public:
  /**
   * construct the Levenberg algorithm, which will use the given Solver for
   * solving the linearized system.
   */
  explicit OptimizationAlgorithmLevenberg(std::unique_ptr<Solver> solver);

  SolverResult solve(int iteration, bool online = false) override;

  void printVerbose(std::ostream& os) const override;
  [[nodiscard]] bool tracksActiveErrors() const override { return true; }

  //! return the currently used damping factor
  [[nodiscard]] double currentLambda() const { return currentLambda_; }

  //! the number of internal iteration if an update step increases chi^2 within
  //! Levenberg-Marquardt
  void setMaxTrialsAfterFailure(int max_trials);

  //! get the number of inner iterations for Levenberg-Marquardt
  [[nodiscard]] int maxTrialsAfterFailure() const {
    return maxTrialsAfterFailure_->value();
  }

  //! return the lambda set by the user, if < 0 the SparseOptimizer will compute
  //! the initial lambda
  double userLambdaInit() { return userLambdaInit_->value(); }
  //! specify the initial lambda used for the first iteraion, if not given the
  //! SparseOptimizer tries to compute a suitable value
  void setUserLambdaInit(double lambda);

  //! choose how the system is damped
  void setDamping(Damping damping);
  [[nodiscard]] Damping damping() const { return damping_->value(); }

  //! return the number of levenberg iterations performed in the last round
  [[nodiscard]] int levenbergIteration() const { return levenbergIterations_; }

 protected:
  // Levenberg parameters
  std::shared_ptr<Property<int>> maxTrialsAfterFailure_;
  std::shared_ptr<Property<double>> userLambdaInit_;
  std::shared_ptr<Property<Damping>> damping_;
  double currentLambda_ = cst(-1.);
  double tau_ = cst(1e-7);
  double goodStepLowerScale_ = cst(1. / 3.);  ///< lower bound for lambda
                                              ///< decrease if a good LM step
  double goodStepUpperScale_ = cst(2. / 3.);  ///< upper bound for lambda
                                              ///< decrease if a good LM step
  double ni_ = cst(2.);
  int levenbergIterations_ = 0;  ///< the number of Levenberg iterations
                                 ///< performed to accept the last step

  /**
   * helper for Levenberg, this function computes the initial damping factor, if
   * the user did not specify an own value, see setUserLambdaInit()
   */
  [[nodiscard]] double computeLambdaInit() const;
  [[nodiscard]] double computeScale() const;

  /**
   * compute D of Damping::kDiagonal from the Hessians of the vertices
   * @param reset take the current Hessian as the one of the first iteration
   */
  void updateDampingDiagonal(bool reset);

  std::vector<double> dampingScale_;     ///< s of Damping::kDiagonal
  std::vector<double> dampingDiagonal_;  ///< D of Damping::kDiagonal

 private:
  std::unique_ptr<Solver> m_solver_;
  std::vector<double> dampingAdd_;  ///< lambda * D
};

}  // namespace g2o

#endif
