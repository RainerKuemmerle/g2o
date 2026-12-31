// g2o - General Graph Optimization
// Copyright (C) 2011 R. Kuemmerle, G.Grisetti, W. Burgard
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

#include <cassert>
#include <fstream>
#include <iostream>
#include <memory>

#include "CLI/CLI.hpp"

#include "g2o/core/sparse_optimizer.h"
#include "g2o/examples/calibration_odom_laser/closed_form_calibration.h"
#include "g2o/examples/calibration_odom_laser/edge_se2_pure_calib.h"
#include "g2o/examples/calibration_odom_laser/gm2dl_io.h"
#include "g2o/examples/calibration_odom_laser/motion_information.h"
#include "g2o/examples/calibration_odom_laser/sclam_helpers.h"
#include "g2o/stuff/macros.h"
#include "g2o/types/data/data_queue.h"
#include "g2o/types/data/robot_laser.h"
#include "g2o/types/sclam2d/odometry_measurement.h"
#include "g2o/types/sclam2d/vertex_odom_differential_params.h"
#include "g2o/types/slam2d/vertex_se2.h"

using std::cerr;
using std::string;

namespace {
Eigen::Vector2d linearSolution;
}

namespace g2o {

class VertexBaseline : public BaseVertex<VertexBaseline, 1, double> {
 public:
  VertexBaseline() = default;

  void oplusImpl(const VectorX::MapType& update) { estimate_ += update[0]; }
};

class EdgeCalib
    : public BaseBinaryEdge<3, OdomAndLaserMotion, VertexSE2, VertexBaseline> {
 public:
  EdgeCalib() = default;

  bool evaluate(bool /*withJacobians*/) override {
    const VertexSE2* laserOffset = vertexXnRaw<0>();
    const VertexBaseline* odomParams = vertexXnRaw<1>();

    // get the calibrated motion given by the odometry
    const double rl = -odomParams->estimate() * linearSolution(0);
    const double rr = odomParams->estimate() * linearSolution(1);
    const VelocityMeasurement calibratedVelocityMeasurement(
        measurement().velocityMeasurement.vl() * rl,
        measurement().velocityMeasurement.vr() * rr,
        measurement().velocityMeasurement.dt());
    const MotionMeasurement mm = OdomConvert::convertToMotion(
        calibratedVelocityMeasurement, odomParams->estimate());
    SE2 Ku_ij;
    Ku_ij.fromVector(mm.measurement());

    const SE2 laserMotionInRobotFrame = laserOffset->estimate() *
                                        measurement().laserMotion *
                                        laserOffset->estimate().inverse();
    const SE2 delta = Ku_ij.inverse() * laserMotionInRobotFrame;
    error_ = delta.toVector();
    return false;
  }
};

namespace {

int run_sclam_pure_calibration(int argc, char** argv) {
  bool fixLaser;
  int maxIterations = 10;
  bool verbose;
  string inputFilename;
  string outputfilename;
  string rawFilename;
  string odomTestFilename;
  string dumpGraphFilename;
  // command line parsing
  CLI::App app{"g2o SCLAM Pure Calibration"};
  app.add_option("-i,--iterations", maxIterations, "perform n iterations");
  app.add_flag("-v", verbose, "verbose output of the optimization process");
  app.add_option("-o,--output", outputfilename,
                 "output final version of the graph");
  app.add_option("--test", odomTestFilename,
                 "apply odometry calibration to some test data");
  app.add_option("--dump", dumpGraphFilename, "write the graph to the disk");
  app.add_flag("--fix_laser", fixLaser,
               "keep the laser offset fixed during optimization");
  app.add_option("gm2dl-input", inputFilename,
                 "gm2dl file which will be processed")
      ->check(CLI::ExistingFile)
      ->required();
  app.add_option("raw-log", rawFilename, "raw log file containing the odometry")
      ->check(CLI::ExistingFile)
      ->required();

  CLI11_PARSE(app, argc, argv);

  SparseOptimizer optimizer;
  optimizer.setVerbose(verbose);

  allocateSolverForSclam(optimizer);

  // loading
  DataQueue odometryQueue;
  const int numLaserOdom = Gm2dlIO::readRobotLaser(rawFilename, odometryQueue);
  if (numLaserOdom == 0) {
    cerr << "No raw information read\n";
    return 0;
  }
  cerr << "Read " << numLaserOdom << " laser readings from file\n";

  Eigen::Vector3d odomCalib(1., 1., 1.);
  SE2 initialLaserPose;
  DataQueue robotLaserQueue;
  const int numRobotLaser =
      Gm2dlIO::readRobotLaser(inputFilename, robotLaserQueue);
  if (numRobotLaser == 0) {
    cerr << "No robot laser read\n";
    return 0;
  }
  {
    auto rl = std::dynamic_pointer_cast<RobotLaser>(
        robotLaserQueue.buffer().begin()->second);
    initialLaserPose = rl->odomPose().inverse() * rl->laserPose();
    cerr << PVAR(initialLaserPose.toVector().transpose()) << '\n';
  }

  // adding the measurements
  std::vector<MotionInformation> motions;
  {
    auto it = robotLaserQueue.buffer().begin();
    auto prevIt = it++;
    for (; it != robotLaserQueue.buffer().end(); ++it) {
      MotionInformation mi;
      auto prevLaser = std::dynamic_pointer_cast<RobotLaser>(prevIt->second);
      auto curLaser = std::dynamic_pointer_cast<RobotLaser>(it->second);
      mi.laserMotion = prevLaser->laserPose().inverse() * curLaser->laserPose();
      // get the motion of the robot in that time interval
      auto prevOdom = std::dynamic_pointer_cast<RobotLaser>(
          odometryQueue.findClosestData(prevLaser->timestamp()));
      auto curOdom = std::dynamic_pointer_cast<RobotLaser>(
          odometryQueue.findClosestData(curLaser->timestamp()));
      mi.odomMotion = prevOdom->odomPose().inverse() * curOdom->odomPose();
      mi.timeInterval = prevOdom->timestamp() - curOdom->timestamp();
      prevIt = it;
      motions.push_back(mi);
    }
  }

  {
    auto laserOffset = std::make_shared<VertexSE2>();
    laserOffset->setId(Gm2dlIO::kIdLaserpose);
    laserOffset->setEstimate(initialLaserPose);
    optimizer.addVertex(laserOffset);
    auto odomParamsVertex = std::make_shared<VertexOdomDifferentialParams>();
    odomParamsVertex->setId(Gm2dlIO::kIdOdomcalib);
    odomParamsVertex->setEstimate(Eigen::Vector3d(1., 1., 1.));
    optimizer.addVertex(odomParamsVertex);
    for (auto& motion : motions) {
      const SE2& odomMotion = motion.odomMotion;
      const SE2& laserMotion = motion.laserMotion;
      const double& timeInterval = motion.timeInterval;
      // add the edge
      const MotionMeasurement mm(odomMotion.translation().x(),
                                 odomMotion.translation().y(),
                                 odomMotion.rotation().angle(), timeInterval);
      OdomAndLaserMotion meas;
      meas.velocityMeasurement = OdomConvert::convertToVelocity(mm);
      meas.laserMotion = laserMotion;
      auto calibEdge = std::make_shared<EdgeSE2PureCalib>();
      calibEdge->setVertex(0, laserOffset);
      calibEdge->setVertex(1, odomParamsVertex);
      calibEdge->setInformation(Eigen::Matrix3d::Identity());
      calibEdge->setMeasurement(meas);
      if (!optimizer.addEdge(calibEdge)) {
        cerr << "Error adding calib edge\n";
      }
    }

    if (fixLaser) {
      cerr << "Fix position of the laser offset\n";
      laserOffset->setFixed(true);
    }

    cerr << "\nPerforming full non-linear estimation\n";
    optimizer.initializeOptimization();
    optimizer.computeActiveErrors();
    optimizer.optimize(maxIterations);
    cerr << "Calibrated laser offset (x, y, theta):"
         << laserOffset->estimate().toVector().transpose() << '\n';
    odomCalib = odomParamsVertex->estimate();
    cerr << "Odometry parameters (scaling factors (v_l, v_r, b)): "
         << odomParamsVertex->estimate().transpose() << '\n';
    optimizer.clear();
  }

  // linear least squares for some parameters
  {
    Eigen::MatrixXd A(motions.size(), 2);
    Eigen::VectorXd x(motions.size());
    for (size_t i = 0; i < motions.size(); ++i) {
      const SE2& odomMotion = motions[i].odomMotion;
      const SE2& laserMotion = motions[i].laserMotion;
      const double& timeInterval = motions[i].timeInterval;
      const MotionMeasurement mm(odomMotion.translation().x(),
                                 odomMotion.translation().y(),
                                 odomMotion.rotation().angle(), timeInterval);
      const VelocityMeasurement velMeas = OdomConvert::convertToVelocity(mm);
      A(i, 0) = velMeas.vl() * timeInterval;
      A(i, 1) = velMeas.vr() * timeInterval;
      x(i) = laserMotion.rotation().angle();
    }
    // linearSolution = (A.transpose() * A).inverse() * A.transpose() * x;
    linearSolution = A.colPivHouseholderQr().solve(x);
    // cout << PVAR(linearSolution.transpose()) << '\n';
  }

  // constructing non-linear least squares
  auto laserOffset = std::make_shared<VertexSE2>();
  laserOffset->setId(Gm2dlIO::kIdLaserpose);
  laserOffset->setEstimate(initialLaserPose);
  optimizer.addVertex(laserOffset);
  auto odomParamsVertex = std::make_shared<VertexBaseline>();
  odomParamsVertex->setId(Gm2dlIO::kIdOdomcalib);
  odomParamsVertex->setEstimate(1.);
  optimizer.addVertex(odomParamsVertex);
  for (auto& motion : motions) {
    const SE2& odomMotion = motion.odomMotion;
    const SE2& laserMotion = motion.laserMotion;
    const double& timeInterval = motion.timeInterval;
    // add the edge
    const MotionMeasurement mm(odomMotion.translation().x(),
                               odomMotion.translation().y(),
                               odomMotion.rotation().angle(), timeInterval);
    OdomAndLaserMotion meas;
    meas.velocityMeasurement = OdomConvert::convertToVelocity(mm);
    meas.laserMotion = laserMotion;
    auto calibEdge = std::make_shared<EdgeCalib>();
    calibEdge->setVertex(0, laserOffset);
    calibEdge->setVertex(1, odomParamsVertex);
    calibEdge->setInformation(Eigen::Matrix3d::Identity());
    calibEdge->setMeasurement(meas);
    if (!optimizer.addEdge(calibEdge)) {
      cerr << "Error adding calib edge\n";
    }
  }

  if (fixLaser) {
    cerr << "Fix position of the laser offset\n";
    laserOffset->setFixed(true);
  }

  cerr << "\nPerforming partial non-linear estimation\n";
  optimizer.initializeOptimization();
  optimizer.computeActiveErrors();
  optimizer.optimize(maxIterations);
  cerr << "Calibrated laser offset (x, y, theta):"
       << laserOffset->estimate().toVector().transpose() << '\n';
  odomCalib(0) = -1. * linearSolution(0) * odomParamsVertex->estimate();
  odomCalib(1) = linearSolution(1) * odomParamsVertex->estimate();
  odomCalib(2) = odomParamsVertex->estimate();
  cerr << "Odometry parameters (scaling factors (v_l, v_r, b)): "
       << odomCalib.transpose() << '\n';

  {
    SE2 closedFormLaser;
    Eigen::Vector3d closedFormOdom;
    ClosedFormCalibration::calibrate(motions, closedFormLaser, closedFormOdom);
    cerr << "\nObtaining closed form solution\n";
    cerr << "Calibrated laser offset (x, y, theta):"
         << closedFormLaser.toVector().transpose() << '\n';
    cerr << "Odometry parameters (scaling factors (v_l, v_r, b)): "
         << closedFormOdom.transpose() << '\n';
  }

  if (!dumpGraphFilename.empty()) {
    cerr << "Writing " << dumpGraphFilename << " ... ";
    optimizer.save(dumpGraphFilename.c_str());
    cerr << "done.\n";
  }

  // optional input of a separate file for applying the odometry calibration
  if (!odomTestFilename.empty()) {
    DataQueue testRobotLaserQueue;
    const int numTestOdom =
        Gm2dlIO::readRobotLaser(odomTestFilename, testRobotLaserQueue);
    if (numTestOdom == 0) {
      cerr << "Unable to read test data\n";
    } else {
      std::ofstream rawStream("odometry_raw.txt");
      std::ofstream calibratedStream("odometry_calibrated.txt");
      auto prev = std::dynamic_pointer_cast<RobotLaser>(
          testRobotLaserQueue.buffer().begin()->second);
      SE2 prevCalibratedPose = prev->odomPose();

      for (const auto& it : testRobotLaserQueue.buffer()) {
        auto cur = std::dynamic_pointer_cast<RobotLaser>(it.second);
        assert(cur);

        const double dt = cur->timestamp() - prev->timestamp();
        const SE2 motion = prev->odomPose().inverse() * cur->odomPose();

        // convert to velocity measurement
        const MotionMeasurement motionMeasurement(
            motion.translation().x(), motion.translation().y(),
            motion.rotation().angle(), dt);
        const VelocityMeasurement velocityMeasurement =
            OdomConvert::convertToVelocity(motionMeasurement);

        // apply calibration
        VelocityMeasurement calibratedVelocityMeasurement = velocityMeasurement;
        calibratedVelocityMeasurement.setVl(odomCalib(0) *
                                            calibratedVelocityMeasurement.vl());
        calibratedVelocityMeasurement.setVr(odomCalib(1) *
                                            calibratedVelocityMeasurement.vr());
        const MotionMeasurement mm = OdomConvert::convertToMotion(
            calibratedVelocityMeasurement, odomCalib(2));

        // combine calibrated odometry with the previous pose
        SE2 remappedOdom;
        remappedOdom.fromVector(mm.measurement());
        const SE2 calOdomPose = prevCalibratedPose * remappedOdom;

        // write output
        rawStream << prev->odomPose().translation().x() << " "
                  << prev->odomPose().translation().y() << " "
                  << prev->odomPose().rotation().angle() << '\n';
        calibratedStream << calOdomPose.translation().x() << " "
                         << calOdomPose.translation().y() << " "
                         << calOdomPose.rotation().angle() << '\n';

        prevCalibratedPose = calOdomPose;
        prev = cur;
      }
      rawStream.close();
      calibratedStream.close();
    }
  }

  return 0;
}
}  // namespace
}  // namespace g2o

int main(int argc, char** argv) {
  return g2o::run_sclam_pure_calibration(argc, argv);
}
