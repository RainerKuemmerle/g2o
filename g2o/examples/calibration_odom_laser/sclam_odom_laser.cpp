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

#include <atomic>
#include <cassert>
#include <csignal>
#include <fstream>
#include <iostream>
#include <memory>

#include "CLI/CLI.hpp"

#include "g2o/core/hyper_dijkstra.h"
#include "g2o/core/sparse_optimizer.h"
#include "g2o/examples/calibration_odom_laser/gm2dl_io.h"
#include "g2o/examples/calibration_odom_laser/sclam_helpers.h"
#include "g2o/stuff/macros.h"
#include "g2o/types/data/data_queue.h"
#include "g2o/types/data/robot_laser.h"
#include "g2o/types/sclam2d/odometry_measurement.h"
#include "g2o/types/sclam2d/vertex_odom_differential_params.h"
#include "g2o/types/slam2d/vertex_se2.h"

using std::cerr;
using std::string;

namespace g2o {

namespace {

std::atomic<bool> hasToStop{false};

void sigquit_handler(int sig) {
  if (sig == SIGINT) {
    hasToStop = true;
    static int cnt = 0;
    if (cnt++ == 2) {
      cerr << " forcing exit\n";
      exit(1);
    }
  }
}

int run_sclam_odom_laser(int argc, char** argv) {
  bool fixLaser;
  int maxIterations = 10;
  bool verbose;
  string inputFilename;
  string outputfilename;
  string rawFilename;
  string odomTestFilename;
  string dumpGraphFilename;
  // command line parsing
  CLI::App app{"g2o SCLAM Odom Laser"};
  app.add_option("-i,--iterations", maxIterations, "perform n iterations");
  app.add_flag("-v", verbose, "verbose output of the optimization process");
  app.add_option("-o,--output", outputfilename,
                 "output final version of the graph");
  app.add_option("--test", odomTestFilename,
                 "apply odometry calibration to some test data");
  app.add_option("--dump", dumpGraphFilename, "write the graph to the disk");
  app.add_flag("--fixLaser", fixLaser,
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
  optimizer.setForceStopFlag(&hasToStop);

  allocateSolverForSclam(optimizer);

  // loading
  if (!Gm2dlIO::readGm2dl(inputFilename, optimizer, false)) {
    cerr << "Error while loading gm2dl file\n";
  }
  DataQueue robotLaserQueue;
  const int numLaserOdom =
      Gm2dlIO::readRobotLaser(rawFilename, robotLaserQueue);
  if (numLaserOdom == 0) {
    cerr << "No raw information read\n";
    return 0;
  }
  cerr << "Read " << numLaserOdom << " laser readings from file\n";

  const bool gaugeFreedom = optimizer.gaugeFreedom();

  auto gauge = optimizer.findGauge();
  if (gaugeFreedom) {
    if (!gauge) {
      cerr << "# cannot find a vertex to fix in this thing\n";
      return 2;
    }
    cerr << "# graph is fixed by node " << gauge->id() << '\n';
    gauge->setFixed(true);

  } else {
    cerr << "# graph is fixed by priors\n";
  }

  addOdometryCalibLinksDifferential(optimizer, robotLaserQueue);

  // sanity check
  auto dummy = std::shared_ptr<HyperGraph>(&optimizer, [](HyperGraph*) {});
  HyperDijkstra d(dummy);
  UniformCostFunction f;
  d.shortestPaths(gauge, f);
  // cerr << PVAR(d.visited().size()) << endl;

  if (d.visited().size() != optimizer.vertices().size()) {
    cerr << "Warning: d.visited().size() != optimizer.vertices().size()\n";
    cerr << "visited: " << d.visited().size() << '\n';
    cerr << "vertices: " << optimizer.vertices().size() << '\n';
    for (auto& it : optimizer.vertices()) {
      auto* v = static_cast<OptimizableGraph::Vertex*>(it.second.get());
      if (d.visited().count(it.second) == 0) {
        cerr << "\t unvisited vertex " << it.first << " "
             << static_cast<void*>(v) << '\n';
        v->setFixed(true);
      }
    }
  }

  for (const auto& it : optimizer.vertices()) {
    auto* v = static_cast<OptimizableGraph::Vertex*>(it.second.get());
    if (v->fixed()) {
      cerr << "\t fixed vertex " << it.first << '\n';
    }
  }

  auto laserOffset = std::dynamic_pointer_cast<VertexSE2>(
      optimizer.vertex(Gm2dlIO::kIdLaserpose));
  auto odomParamsVertex =
      std::dynamic_pointer_cast<VertexOdomDifferentialParams>(
          optimizer.vertex(Gm2dlIO::kIdOdomcalib));

  if (fixLaser) {
    cerr << "Fix position of the laser offset" << '\n';
    laserOffset->setFixed(true);
  }

  signal(SIGINT, sigquit_handler);
  cerr << "Doing full estimation\n";
  optimizer.initializeOptimization();
  optimizer.computeActiveErrors();
  cerr << "Initial chi2 = " << FIXED(optimizer.chi2()) << '\n';

  const int i = optimizer.optimize(maxIterations);
  if (maxIterations > 0 && !i) {
    cerr << "optimize failed, result might be invalid\n";
  }

  if (laserOffset) {
    cerr << "Calibrated laser offset (x, y, theta):"
         << laserOffset->estimate().toVector().transpose() << '\n';
  }

  if (odomParamsVertex) {
    cerr << "Odometry parameters (scaling factors (v_l, v_r, b)): "
         << odomParamsVertex->estimate().transpose() << '\n';
  }

  cerr << "vertices: " << optimizer.vertices().size() << '\n';
  cerr << "edges: " << optimizer.edges().size() << '\n';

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
      Vector3 odomCalib =
          odomParamsVertex ? odomParamsVertex->estimate() : Vector3::Ones();
      auto prev = std::dynamic_pointer_cast<RobotLaser>(
          testRobotLaserQueue.buffer().begin()->second);
      SE2 prevCalibratedPose = prev->odomPose();

      for (const auto& it : testRobotLaserQueue.buffer()) {
        auto cur = std::dynamic_pointer_cast<RobotLaser>(it.second);
        assert(cur);

        const double dt = cur->timestamp() - prev->timestamp();
        const SE2 motion = prev->odomPose().inverse() * cur->odomPose();

        // convert to velocity Measurement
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
        MotionMeasurement mm = OdomConvert::convertToMotion(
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
    }
  }

  if (!outputfilename.empty()) {
    Gm2dlIO::updateLaserData(optimizer);
    cerr << "Writing " << outputfilename << " ... ";
    const bool writeStatus = Gm2dlIO::writeGm2dl(outputfilename, optimizer);
    cerr << (writeStatus ? "done." : "failed") << '\n';
  }

  return 0;
}

}  // namespace

}  // namespace g2o

int main(int argc, char** argv) {
  return g2o::run_sclam_odom_laser(argc, argv);
}
