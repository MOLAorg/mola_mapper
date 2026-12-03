/*               _
 _ __ ___   ___ | | __ _
| '_ ` _ \ / _ \| |/ _` | Modular Optimization framework for
| | | | | | (_) | | (_| | Localization and mApping (MOLA)
|_| |_| |_|\___/|_|\__,_| https://github.com/MOLAorg/mola

 Copyright (C) 2018-2026 Jose Luis Blanco, University of Almeria,
                         and individual contributors.
 SPDX-License-Identifier: GPL-3.0
 See LICENSE for full license information.
 Closed-source licenses available upon request, for this package
 alone or in combination with the complete SLAM system.
*/
/**
 * @file   test-loop-edge-accuracy.cpp
 * @brief  The loop edges of the production detector pipeline, against the true
 *         relative poses, on a simulated warehouse run that revisits its start.
 * @author Jose Luis Blanco Claraco
 * @date   2026
 */

#include <mola_mapper/Mapper.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/io/vector_loadsave.h>
#include <mrpt/maps/CSimpleMap.h>
#include <mrpt/poses/Lie/SO.h>
#include <mrpt/system/filesystem.h>

#include <algorithm>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <vector>

namespace
{
using mrpt::poses::CPose3D;

/// The production loop closure pipeline, with its `ros2 pkg prefix` lookup of the
/// mola_sm_loop_closure pipelines replaced by their install directory, so the test
/// does not need the `ros2` command line tool.
std::string lc_pipeline_file()
{
  std::string txt = mrpt::io::file_get_contents(MOLA_MAPPER_LC_PIPELINE);
  const std::string from =
    "$(ros2 pkg prefix mola_sm_loop_closure)/share/mola_sm_loop_closure/pipelines";
  const auto pos = txt.find(from);
  ASSERT_(pos != std::string::npos);
  txt.replace(pos, from.size(), MOLA_SM_LC_PIPELINES_DIR);
  const std::string out = mrpt::system::getTempFileName() + "_lc_pipeline.yaml";
  std::ofstream(out) << txt;
  return out;
}

constexpr double YAW_DRIFT_DEG = 0.2;  // per keyframe
// Limits on the median edge error. Measured: 24 mm / 0.28 deg; a pipeline
// that stops its ICP before the final pairing threshold gives 44 mm / 0.46 deg.
constexpr double MAX_MEDIAN_ERROR_XYZ = 0.035;  // [m]
constexpr double MAX_MEDIAN_ERROR_DEG = 0.40;   // [deg]

double median(std::vector<double> v)
{
  ASSERT_(!v.empty());
  std::nth_element(v.begin(), v.begin() + v.size() / 2, v.end());
  return v[v.size() / 2];
}

void test_loop_edges_match_the_true_relative_poses()
{
  mrpt::maps::CSimpleMap sm;
  ASSERT_(sm.loadFromFile(MOLA_TEST_WAREHOUSE_SIMPLEMAP));
  ASSERT_GT_(sm.size(), 10U);

  // The production detector pipeline, with candidates closer in time for this
  // short run, and no deskew (the simulated clouds have no point stamps):
  ::setenv("MIN_FRAMES_BETWEEN_LC", "20", 1);
  ::setenv("MOLA_DESKEW_METHOD", "MotionCompensationMethod::None", 1);
  const std::string loopsFile = mrpt::system::getTempFileName() + "_loops.txt";
  auto m = std::make_shared<mola::mapper::Mapper>();
  m->setMinLoggingLevel(mrpt::system::LVL_WARN);
  m->initialize(mrpt::containers::yaml::FromText(
    std::string(R"###(
params:
  reference_frame_name: "map"
  enable_optimizer_thread: false
  gnss_sensor_labels_re: ""
  loop_closure_enabled: true
  enable_loop_closure_thread: false
  loop_closure_finalize_rounds: 0
  output_loop_closures: ")###") +
    loopsFile + R"###("
  loop_closure_pipeline_file: ")###" +
    lc_pipeline_file() + "\"\n"));

  // An odometry that drifts in heading, so the loop candidates start off:
  std::vector<CPose3D> gt;
  CPose3D odo = sm.get(0).pose->getMeanVal();
  for (std::size_t i = 0; i < sm.size(); i++) {
    gt.push_back(sm.get(i).pose->getMeanVal());
    if (i > 0) {
      odo = odo + (gt[i] - gt[i - 1]) + CPose3D(0, 0, 0, mrpt::DEG2RAD(YAW_DRIFT_DEG), 0, 0);
    }
    const auto & sf = sm.get(i).sf;
    mola::SharedKeyframeMap::KeyframeInsertRequest req;
    req.timestamp = sf->getObservationByIndex(0)->timestamp;
    req.source_frame_id = "lidar_odom_kf";
    req.pose_in_source.mean = odo;
    req.pose_in_source.cov.setDiagonal(1e-6);
    req.observations = *sf;
    ASSERT_(m->requestInsertKeyframe(req).has_value());
  }
  m->optimize_now();
  ASSERT_GT_(m->run_loop_closure_scan_now(true), 0U);
  m->finalize();

  // Each accepted edge (pose of `to` seen from `from`) against the true one:
  std::vector<double> errXyz;
  std::vector<double> errAngDeg;
  std::ifstream f(loopsFile);
  std::string line;
  while (std::getline(f, line)) {
    if (line.empty() || line[0] == '#') {
      continue;
    }
    std::istringstream ss(line);
    std::size_t from = 0;
    std::size_t to = 0;
    double x = 0;
    double y = 0;
    double z = 0;
    double yaw = 0;
    double pitch = 0;
    double roll = 0;
    ss >> from >> to >> x >> y >> z >> yaw >> pitch >> roll;
    ASSERT_LT_(from, gt.size());
    ASSERT_LT_(to, gt.size());
    const CPose3D err = (gt[to] - gt[from]) - CPose3D(x, y, z, yaw, pitch, roll);
    errXyz.push_back(err.translation().norm());
    errAngDeg.push_back(
      mrpt::RAD2DEG(mrpt::poses::Lie::SO<3>::log(err.getRotationMatrix()).norm()));
  }
  std::cout << "Loop edges: " << errXyz.size() << ", error median " << 1e3 * median(errXyz)
            << " mm / " << median(errAngDeg) << " deg, max "
            << 1e3 * *std::max_element(errXyz.begin(), errXyz.end()) << " mm / "
            << *std::max_element(errAngDeg.begin(), errAngDeg.end()) << " deg\n";
  ASSERT_GT_(errXyz.size(), 0U);
  ASSERT_LT_(median(errXyz), MAX_MEDIAN_ERROR_XYZ);
  ASSERT_LT_(median(errAngDeg), MAX_MEDIAN_ERROR_DEG);
}

}  // namespace

int main()
{
  try {
    test_loop_edges_match_the_true_relative_poses();
    std::cout << "All tests passed.\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << "Error: " << e.what() << "\n";
    return 1;
  }
}
