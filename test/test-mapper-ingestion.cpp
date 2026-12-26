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
 * @file   test-mapper-ingestion.cpp
 * @brief  Unit tests of the Mapper module itself: what it attaches to each
 *         keyframe (GNSS, gravity, gyroscope rotation) and the end of run
 *         outputs.
 * @author Jose Luis Blanco Claraco
 * @date   2026
 */

#include <mola_mapper/GlobalGraphIO.h>
#include <mola_mapper/Mapper.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/format.h>
#include <mrpt/math/wrap2pi.h>
#include <mrpt/obs/CObservationComment.h>
#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/obs/CObservationOdometry.h>
#include <mrpt/system/filesystem.h>

#include <Eigen/Dense>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <memory>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <vector>

namespace
{
using mrpt::poses::CPose3D;

constexpr double T0 = 1.8e9;  // a realistic epoch [s]

mrpt::Clock::time_point at(double t) { return mrpt::Clock::fromDouble(T0 + t); }

std::shared_ptr<mola::mapper::Mapper> make_mapper(const std::string & extraParams)
{
  auto m = std::make_shared<mola::mapper::Mapper>();
  m->setMinLoggingLevel(mrpt::system::LVL_WARN);
  const std::string yaml = std::string(R"###(
params:
  reference_frame_name: "map"
  enable_optimizer_thread: false
  loop_closure_enabled: false
  gnss_sensor_labels_re: "gps"
  gnss_max_time_offset: 0.5
  imu_gravity_window: 1.0
  imu_gravity_min_samples: 10
)###") + extraParams;
  m->initialize(mrpt::containers::yaml::FromText(yaml));
  return m;
}

void insert_keyframe(mola::mapper::Mapper & m, double t, const CPose3D & poseInOdom)
{
  mola::SharedKeyframeMap::KeyframeInsertRequest req;
  req.timestamp = at(t);
  req.source_frame_id = "lidar_odom_kf";
  req.pose_in_source.mean = poseInOdom;
  req.pose_in_source.cov.setDiagonal(1e-6);
  ASSERT_(m.requestInsertKeyframe(req).has_value());
}

mrpt::obs::CObservationGPS::Ptr gnss(double t, bool gga)
{
  auto o = mrpt::obs::CObservationGPS::Create();
  o->sensorLabel = "gps";
  o->timestamp = at(t);
  if (gga) {
    mrpt::obs::gnss::Message_NMEA_GGA msg;
    msg.fields.latitude_degrees = 36.8287;
    msg.fields.longitude_degrees = -2.4073;
    msg.fields.altitude_meters = 50.0;
    msg.fields.fix_quality = 1;
    o->setMsg(msg);
  } else {
    mrpt::obs::gnss::Message_NMEA_RMC msg;
    msg.fields.latitude_degrees = 36.8287;
    msg.fields.longitude_degrees = -2.4073;
    msg.fields.validity_char = 'A';
    o->setMsg(msg);
  }
  return o;
}

/// GNSS readings attached to each keyframe of the central map, by their time [s].
std::vector<std::vector<double>> attached_gnss(const mola::mapper::Mapper & m)
{
  std::vector<std::vector<double>> out;
  const auto sm = m.simple_map();
  for (const auto & [pose, sf, twist] : sm) {
    out.emplace_back();
    for (const auto & o : *sf) {
      if (std::dynamic_pointer_cast<mrpt::obs::CObservationGPS>(o)) {
        out.back().push_back(mrpt::Clock::toDouble(o->timestamp) - T0);
      }
    }
  }
  return out;
}

/** Each GNSS reading goes to the keyframe nearest in time (within the limit),
 *  only once a keyframe at or after it exists; a closer reading replaces it;
 *  readings without a position fix message (GGA) are ignored. */
void test_gnss_attachment()
{
  auto m = make_mapper("");
  insert_keyframe(*m, 0.0, CPose3D::Identity());
  m->onNewObservation(gnss(0.9, true));  // pending: no keyframe after it yet
  ASSERT_(attached_gnss(*m)[0].empty());

  insert_keyframe(*m, 1.0, CPose3D(1, 0, 0, 0, 0, 0));
  m->onNewObservation(gnss(1.05, true));   // closer to keyframe 1: replaces 0.9
  m->onNewObservation(gnss(1.01, false));  // even closer, but no GGA: ignored
  m->onNewObservation(gnss(1.30, true));   // farther than 1.05: dropped
  insert_keyframe(*m, 2.0, CPose3D(2, 0, 0, 0, 0, 0));
  m->onNewObservation(gnss(2.6, true));  // pending until keyframe 3
  m->onNewObservation(gnss(9.0, true));  // never near a keyframe
  insert_keyframe(*m, 3.0, CPose3D(3, 0, 0, 0, 0, 0));

  const auto g = attached_gnss(*m);
  ASSERT_EQUAL_(g.size(), 4U);
  ASSERT_(g[0].empty());
  ASSERT_EQUAL_(g[1].size(), 1U);
  ASSERT_NEAR_(g[1][0], 1.05, 1e-3);
  ASSERT_(g[2].empty());
  ASSERT_EQUAL_(g[3].size(), 1U);
  ASSERT_NEAR_(g[3][0], 2.6, 1e-3);
  std::cout << "GNSS attachment   OK\n";
}

mrpt::obs::CObservationImage::Ptr image(double t, const std::string & label = "cam")
{
  auto o = mrpt::obs::CObservationImage::Create();
  o->sensorLabel = label;
  o->timestamp = at(t);
  o->image = mrpt::img::CImage(16, 8, mrpt::img::CH_RGB);
  return o;
}

/// Images attached to each keyframe of the central map, by their time [s].
std::vector<std::vector<double>> attached_images(const mola::mapper::Mapper & m)
{
  std::vector<std::vector<double>> out;
  for (const auto & [pose, sf, twist] : m.simple_map()) {
    out.emplace_back();
    for (const auto & o : *sf) {
      if (std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o)) {
        out.back().push_back(mrpt::Clock::toDouble(o->timestamp) - T0);
      }
    }
  }
  return out;
}

/** Camera images follow the GNSS rule (nearest keyframe, a closer one replaces
 *  it), per camera. An image is written to a file, and replaced in the
 *  keyframe by a reference to it, once no closer one can come; the rest at
 *  the end. The input observations keep their pixels. */
void test_image_attachment()
{
  const std::string sm = mrpt::system::getTempFileName() + "_mapper.simplemap";
  const std::string dir = mrpt::system::fileNameChangeExtension(sm, "") + "_Images";
  auto m = make_mapper(
    "  image_sensor_labels_re: \"cam.*\"\n"
    "  image_max_time_offset: 0.5\n"
    "  image_format: png\n"
    "  output_simplemap: \"" +
    sm + "\"\n");
  std::vector<mrpt::obs::CObservationImage::Ptr> inputs;
  const auto feed = [&](double t, const std::string & label = "cam") {
    inputs.push_back(image(t, label));
    m->onNewObservation(inputs.back());
  };
  insert_keyframe(*m, 0.0, CPose3D::Identity());
  feed(0.9);  // pending: no keyframe after it yet
  insert_keyframe(*m, 1.0, CPose3D(1, 0, 0, 0, 0, 0));
  // All pending until keyframe 2:
  feed(1.02);           // closer to keyframe 1: replaces 0.9
  feed(1.03, "cam_r");  // another camera: its own slot
  feed(1.30);           // farther than 1.02: dropped
  insert_keyframe(*m, 2.0, CPose3D(2, 0, 0, 0, 0, 0));
  const auto file102 = mrpt::system::pathJoin({dir, mrpt::format("cam_%.09f.png", T0 + 1.02)});
  ASSERT_(!mrpt::system::fileExists(file102));
  feed(2.6);  // pending until keyframe 3
  // A later image came: 1.02 is final, and written by a background thread:
  for (int i = 0; i < 200 && !mrpt::system::fileExists(file102); i++) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  ASSERT_(mrpt::system::fileExists(file102));
  insert_keyframe(*m, 3.0, CPose3D(3, 0, 0, 0, 0, 0));
  m->finalize();

  const auto g = attached_images(*m);
  ASSERT_EQUAL_(g.size(), 4U);
  ASSERT_(g[0].empty());
  ASSERT_EQUAL_(g[1].size(), 2U);
  ASSERT_(g[2].empty());
  ASSERT_EQUAL_(g[3].size(), 1U);
  ASSERT_NEAR_(g[3][0], 2.6, 1e-3);
  ASSERT_(mrpt::system::fileExists(
    mrpt::system::pathJoin({dir, mrpt::format("cam_r_%.09f.png", T0 + 1.03)})));
  ASSERT_(mrpt::system::fileExists(
    mrpt::system::pathJoin({dir, mrpt::format("cam_%.09f.png", T0 + 2.6)})));
  ASSERT_(!mrpt::system::fileExists(
    mrpt::system::pathJoin({dir, mrpt::format("cam_%.09f.png", T0 + 0.9)})));
  for (const auto & [pose, sf, twist] : m->simple_map()) {
    for (const auto & o : *sf) {
      if (const auto img = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o); img) {
        ASSERT_(img->image.isExternallyStored());
      }
    }
  }
  for (const auto & in : inputs) {
    ASSERT_(!in->image.isExternallyStored());
    ASSERT_EQUAL_(in->image.getWidth(), 16);
  }
  std::cout << "Image attachment  OK\n";
}

/** The gravity observation of a keyframe averages the accelerometer of one IMU
 *  only (the first one matching the regex), with its own sensor pose. */
void test_gravity_from_a_single_imu()
{
  auto m = make_mapper("  imu_sensor_labels_re: \"imu.*\"\n");
  const auto poseB = CPose3D(0, 0, 0, 0, mrpt::DEG2RAD(90.0), 0);
  for (int i = 0; i <= 200; i++) {
    const double t = i * 0.01;
    for (const char * label : {"imu_a", "imu_b"}) {
      auto o = mrpt::obs::CObservationIMU::Create();
      o->sensorLabel = label;
      o->timestamp = at(t);
      const bool isA = std::string(label) == "imu_a";
      o->sensorPose = isA ? CPose3D::Identity() : poseB;
      // The same gravity, seen from each mounting:
      o->set(mrpt::obs::IMU_X_ACC, isA ? 0.0 : -9.81);
      o->set(mrpt::obs::IMU_Y_ACC, 0.0);
      o->set(mrpt::obs::IMU_Z_ACC, isA ? 9.81 : 0.0);
      m->onNewObservation(o);
    }
  }
  insert_keyframe(*m, 1.5, CPose3D::Identity());

  const auto sm = m->simple_map();
  const auto & [pose, sf, twist] = *sm.begin();
  int n = 0;
  for (const auto & o : *sf) {
    if (auto imu = std::dynamic_pointer_cast<mrpt::obs::CObservationIMU>(o); imu) {
      n++;
      ASSERT_EQUAL_(imu->sensorLabel, std::string("imu_a"));
      ASSERT_NEAR_(imu->get(mrpt::obs::IMU_X_ACC), 0.0, 1e-9);
      ASSERT_NEAR_(imu->get(mrpt::obs::IMU_Z_ACC), 9.81, 1e-9);
      ASSERT_NEAR_((imu->sensorPose - CPose3D::Identity()).translation().norm(), 0.0, 1e-9);
    }
  }
  ASSERT_EQUAL_(n, 1);
  std::cout << "Gravity from a single IMU   OK\n";
}

/** A keyframe inserted before the IMU readings of its window arrive (a lagging
 *  IMU stream) still gets its gravity, once, when they do. */
void test_gravity_when_imu_arrives_late()
{
  auto m = make_mapper("  imu_sensor_labels_re: \"imu.*\"\n");
  const auto feed = [&](double from, double to) {
    for (double t = from; t <= to + 1e-9; t += 0.01) {
      auto o = mrpt::obs::CObservationIMU::Create();
      o->sensorLabel = "imu_a";
      o->timestamp = at(t);
      o->set(mrpt::obs::IMU_X_ACC, 0.0);
      o->set(mrpt::obs::IMU_Y_ACC, 0.0);
      o->set(mrpt::obs::IMU_Z_ACC, 9.81);
      m->onNewObservation(o);
    }
  };
  feed(0.0, 0.2);  // known IMU, but not enough readings before the keyframe yet
  insert_keyframe(*m, 1.5, CPose3D::Identity());
  feed(0.21, 3.0);

  const auto count_gravity = [&]() {
    int n = 0;
    const auto sm = m->simple_map();
    for (const auto & o : *sm.begin()->sf) {
      if (std::dynamic_pointer_cast<mrpt::obs::CObservationIMU>(o)) {
        n++;
      }
    }
    return n;
  };
  ASSERT_EQUAL_(count_gravity(), 1);
  feed(3.01, 4.0);
  ASSERT_EQUAL_(count_gravity(), 1);  // not attached twice
  std::cout << "Gravity with a lagging IMU   OK\n";
}

/** A 20 m square at 1 m/s, a keyframe per second, with LiDAR odometry losing
 *  2 deg per 90 deg turn; the gyroscope is mounted rolled 90 deg, so the vehicle
 *  yaw rate appears on another sensor axis. Returns the final heading error and
 *  the max roll/pitch error [deg]. */
std::pair<double, double> run_square_with_gyro(bool withGyro)
{
  auto m = make_mapper(
    std::string("  gnss_sensor_labels_re: \"\"\n  gyro_sensor_labels_re: \"") +
    (withGyro ? "imu" : "") +
    "\"\n  gyro_require_bias_estimate: false\n  graph:\n    use_gnss: false\n    use_imu_gravity: "
    "false\n");
  const CPose3D sensorPose(0.1, 0, 0.2, 0, 0, mrpt::DEG2RAD(90.0));
  const auto Rvs = sensorPose.getRotationMatrix();

  CPose3D gt;
  CPose3D odo;
  std::vector<CPose3D> gtPoses;
  double t = 0;
  insert_keyframe(*m, t, odo);
  gtPoses.push_back(gt);
  for (int side = 0; side < 4; side++) {
    for (int i = 0; i < 20; i++) {
      const bool turn = (i == 19);
      // One second: 1 m forward, plus a 90 deg turn in place at the corners.
      const double wz = turn ? M_PI / 2 : 0.0;
      for (int k = 1; k <= 100; k++) {
        // Vehicle rate seen in the sensor frame: w_s = R_vs^T * w_v
        const Eigen::Vector3d ws = Rvs.asEigen().transpose() * Eigen::Vector3d(0.0, 0.0, wz);
        auto o = mrpt::obs::CObservationIMU::Create();
        o->sensorLabel = "imu";
        o->timestamp = at(t + 0.01 * k);
        o->sensorPose = sensorPose;
        o->set(mrpt::obs::IMU_WX, ws[0]);
        o->set(mrpt::obs::IMU_WY, ws[1]);
        o->set(mrpt::obs::IMU_WZ, ws[2]);
        m->onNewObservation(o);
      }
      t += 1.0;
      const CPose3D step(1.0, 0, 0, turn ? M_PI / 2 : 0.0, 0, 0);
      gt = gt + step;
      odo = odo + step + CPose3D(0, 0, 0, turn ? mrpt::DEG2RAD(2.0) : 0.0, 0, 0);
      insert_keyframe(*m, t, odo);
      gtPoses.push_back(gt);
    }
  }
  m->optimize_now();
  const auto est = m->keyframe_poses();
  ASSERT_EQUAL_(est.size(), gtPoses.size());
  double maxTilt = 0;
  for (std::size_t i = 0; i < est.size(); i++) {
    maxTilt = std::max(
      {maxTilt, std::abs(mrpt::math::wrapToPi(est[i].pitch() - gtPoses[i].pitch())),
       std::abs(mrpt::math::wrapToPi(est[i].roll() - gtPoses[i].roll()))});
  }
  const double yawErr = std::abs(mrpt::math::wrapToPi(est.back().yaw() - gtPoses.back().yaw()));
  return {mrpt::RAD2DEG(yawErr), mrpt::RAD2DEG(maxTilt)};
}

void test_gyro_rotation_in_vehicle_frame()
{
  const auto [yawNoGyro, tiltNoGyro] = run_square_with_gyro(false);
  const auto [yawGyro, tiltGyro] = run_square_with_gyro(true);
  std::cout << "Gyro (rolled mounting): final heading error " << yawNoGyro << " deg without, "
            << yawGyro << " deg with it; max roll/pitch error " << tiltGyro << " deg\n";
  ASSERT_GT_(yawNoGyro, 7.0);
  ASSERT_LT_(yawGyro, 2.0);
  ASSERT_LT_(tiltGyro, 0.5);
}

/** An output that cannot be written does not prevent the others. */
void test_outputs_survive_a_failing_one()
{
  const std::string tum = mrpt::system::getTempFileName() + "_mapper.tum";
  auto m = make_mapper(
    "  output_graph_input: \"/nonexistent_dir_mola_mapper/graph\"\n"
    "  output_loop_closures: \"/nonexistent_dir_mola_mapper/loops.txt\"\n"
    "  output_tum_trajectory: \"" +
    tum + "\"\n");
  for (int i = 0; i < 3; i++) {
    insert_keyframe(*m, i, CPose3D(i, 0, 0, 0, 0, 0));
  }
  m->finalize();
  ASSERT_(mrpt::system::fileExists(tum));
  mrpt::system::deleteFile(tum);
  std::cout << "Outputs survive a failing one   OK\n";
}

#if defined(MOLA_KERNEL_SHARED_KEYFRAME_MAP_HAS_SNAPSHOT)
/** The snapshot has every keyframe pose and the observations from the id asked
 *  for; solves change the revision; the map is final after finalize(). */
void test_keyframe_map_snapshot()
{
  auto m = make_mapper("  output_simplemap: \"/nonexistent_dir_mola_mapper/map.simplemap\"\n");
  for (int i = 0; i < 4; i++) {
    insert_keyframe(*m, i, CPose3D(i, 0, 0, 0, 0, 0));
  }
  const mola::SharedKeyframeMap & map = *m;
  const auto s0 = map.keyframe_map_snapshot(1);
  ASSERT_(s0.has_value());
  ASSERT_EQUAL_(s0->poses.size(), 4UL);
  ASSERT_EQUAL_(s0->timestamps.size(), 4UL);
  ASSERT_EQUAL_(s0->first_id, 1UL);
  ASSERT_EQUAL_(s0->observations.size(), 3UL);
  ASSERT_(!s0->is_final);
  ASSERT_EQUAL_(s0->map_file, std::string("/nonexistent_dir_mola_mapper/map.simplemap"));
  ASSERT_NEAR_(mrpt::Clock::toDouble(s0->timestamps[2]) - T0, 2.0, 1e-6);
  ASSERT_NEAR_(s0->poses[3].x(), 3.0, 1e-9);
  ASSERT_(map.keyframe_map_snapshot(4)->observations.empty());

  m->optimize_now();
  const auto s1 = map.keyframe_map_snapshot(4);
  ASSERT_GT_(s1->poses_revision, s0->poses_revision);
  ASSERT_(!s1->is_final);

  m->finalize();
  const auto s2 = map.keyframe_map_snapshot(4);
  ASSERT_(s2->is_final);
  ASSERT_GE_(s2->poses_revision, s1->poses_revision);
  std::cout << "Keyframe map snapshot   OK\n";
}
#endif

#if defined(MOLA_MAPPER_HAS_KEYFRAME_METADATA)
/** Keyframe metadata from other modules is merged into the front end's comment,
 *  which is kept byte for byte; finalize() waits for the last values. */
void test_keyframe_metadata()
{
  const std::string dir = mrpt::system::getTempFileName() + "_mapper_metadata";
  ASSERT_(mrpt::system::createDirectory(dir));
  const std::string smFile = dir + "/map.simplemap";
  auto m = make_mapper("  output_simplemap: \"" + smFile + "\"\n");
  const std::string frontEnd = "frame_bbox_min: '[-1 -1 -1]'\nframe_bbox_max: '[1 1 1]'\n";
  for (int i = 0; i < 3; i++) {
    mola::SharedKeyframeMap::KeyframeInsertRequest req;
    req.timestamp = at(i);
    req.source_frame_id = "lidar_odom_kf";
    req.pose_in_source.mean = CPose3D(i, 0, 0, 0, 0, 0);
    req.pose_in_source.cov.setDiagonal(1e-6);
    if (i != 2) {
      auto c = mrpt::obs::CObservationComment::Create();
      c->timestamp = at(i);
      c->sensorLabel = "metadata";
      c->text = frontEnd;
      req.observations.insert(c);
    }
    ASSERT_(m->requestInsertKeyframe(req).has_value());
  }
  mola::SharedKeyframeMap & map = *m;
  const auto place = [](int id) {
    mrpt::containers::yaml y = mrpt::containers::yaml::Map();
    y["id"] = id;
    return y;
  };
  ASSERT_(map.set_keyframe_metadata("place", {{0, place(7)}, {1, place(7)}, {2, place(8)}}, false));
  ASSERT_(map.set_keyframe_metadata("place", {{1, mrpt::containers::yaml()}}, false));

  const auto check = [&](const mrpt::maps::CSimpleMap & sm, int lastId) {
    ASSERT_EQUAL_(sm.size(), 3UL);
    const auto c0 = mp2p_icp::find_keyframe_metadata_obs(*sm.get(0).sf);
    ASSERT_(c0);
    ASSERT_EQUAL_(c0->text.substr(0, frontEnd.size()), frontEnd);
    ASSERT_EQUAL_(
      mp2p_icp::get_keyframe_metadata(*sm.get(0).sf).value()["place"]["id"].as<int>(), 7);
    // Removed: only the front end's entries
    ASSERT_EQUAL_(mp2p_icp::find_keyframe_metadata_obs(*sm.get(1).sf)->text, frontEnd);
    // Without a comment of its own: a new one, at the keyframe time
    const auto c2 = mp2p_icp::find_keyframe_metadata_obs(*sm.get(2).sf);
    ASSERT_(c2);
    ASSERT_NEAR_(mrpt::Clock::toDouble(c2->timestamp) - T0, 2.0, 1e-6);
    ASSERT_EQUAL_(
      mp2p_icp::get_keyframe_metadata(*sm.get(2).sf).value()["place"]["id"].as<int>(), lastId);
  };
  check(m->simple_map(), 8);

  // The writer sends its last values once the map is final; finalize() waits
  std::thread writer([&] {
    for (int k = 0; k < 500; k++) {
      if (map.keyframe_map_snapshot(3)->is_final) {
        std::this_thread::sleep_for(std::chrono::milliseconds(200));
        map.set_keyframe_metadata("place", {{2, place(9)}}, true);
        return;
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  });
  {
    // The writer thread is joined whatever finalize() does
    struct Joiner
    {
      std::thread & t;
      ~Joiner() { t.join(); }
    } joiner{writer};
    m->finalize();
  }
  // Too late: the map was saved
  ASSERT_(!map.set_keyframe_metadata("late", {{0, place(1)}}, true));
  mrpt::maps::CSimpleMap saved;
  ASSERT_(saved.loadFromFile(smFile));
  check(saved, 9);
  // The keyframe observations in the map itself are not changed:
  const auto snap = map.keyframe_map_snapshot(0);
  ASSERT_EQUAL_(mp2p_icp::find_keyframe_metadata_obs(snap->observations.at(0))->text, frontEnd);
  mrpt::system::deleteFilesInDirectory(dir, true);
  std::cout << "Keyframe metadata   OK\n";
}

/** The end-of-run contract of set_keyframe_metadata(): registration, first
 *  values after the map is final, the inactivity timeout, bad input. */
void test_keyframe_metadata_contract()
{
  using mrpt::containers::yaml;
  const std::string dir = mrpt::system::getTempFileName() + "_mapper_metadata_contract";
  ASSERT_(mrpt::system::createDirectory(dir));
  const auto value = [](int v) { return yaml(v); };
  const auto savedValue = [](const std::string & file, std::size_t k, const std::string & key) {
    mrpt::maps::CSimpleMap sm;
    ASSERT_(sm.loadFromFile(file));
    const auto md = mp2p_icp::get_keyframe_metadata(*sm.get(k).sf);
    return (md && md->has(key)) ? std::optional<int>((*md)[key].as<int>()) : std::nullopt;
  };
  const auto seconds = [](const auto & f) {
    const auto t0 = std::chrono::steady_clock::now();
    f();
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
  };

  // Before initialize(): nothing
  {
    mola::mapper::Mapper m;
    const mola::SharedKeyframeMap & map = m;
    ASSERT_(!map.keyframe_map_snapshot(0).has_value());
    ASSERT_(!m.set_keyframe_metadata("place", {}, false));
  }

  // Registered early, first values after the map is final: saved
  {
    const std::string f = dir + "/late_first.simplemap";
    auto m = make_mapper("  output_simplemap: \"" + f + "\"\n");
    for (int i = 0; i < 2; i++) {
      insert_keyframe(*m, i, CPose3D(i, 0, 0, 0, 0, 0));
    }
    mola::SharedKeyframeMap & map = *m;
    // Invalid keys, unknown keyframes:
    ASSERT_(!map.set_keyframe_metadata("", {}, false));
    ASSERT_(!map.set_keyframe_metadata("bad key", {}, false));
    ASSERT_(!map.set_keyframe_metadata("version", {}, false));
    ASSERT_(!map.set_keyframe_metadata("a", {{2, value(1)}}, false));
    ASSERT_(map.set_keyframe_metadata("a", {}, false));  // registers the key
    std::thread writer([&] {
      while (!map.keyframe_map_snapshot(2)->is_final) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      map.set_keyframe_metadata("a", {{1, value(5)}}, true);
    });
    struct Joiner
    {
      std::thread & t;
      ~Joiner() { t.join(); }
    } joiner{writer};
    m->finalize();
    ASSERT_EQUAL_(savedValue(f, 1, "a").value(), 5);
  }

  // A writer that never sends its last values: saved after the inactivity
  // timeout, which every write restarts
  {
    const std::string f = dir + "/timeout.simplemap";
    auto m = make_mapper("  output_simplemap: \"" + f + "\"\n  keyframe_metadata_timeout: 0.3\n");
    for (int i = 0; i < 2; i++) {
      insert_keyframe(*m, i, CPose3D(i, 0, 0, 0, 0, 0));
    }
    mola::SharedKeyframeMap & map = *m;
    ASSERT_(map.set_keyframe_metadata("b", {{0, value(1)}}, false));
    // Writes every 0.1 s for 1 s keep the map waiting:
    std::thread writer([&] {
      while (!map.keyframe_map_snapshot(2)->is_final) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      for (int k = 2; k <= 11; k++) {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        map.set_keyframe_metadata("b", {{0, value(k)}}, false);
      }
    });
    double waited = 0;
    {
      struct Joiner
      {
        std::thread & t;
        ~Joiner() { t.join(); }
      } joiner{writer};
      waited = seconds([&] { m->finalize(); });
    }
    std::cout << "  waited " << waited << " s for a writer that never finished\n";
    ASSERT_GT_(waited, 0.9);
    ASSERT_LT_(waited, 5.0);
    ASSERT_EQUAL_(savedValue(f, 0, "b").value(), 11);
    // Later writes are refused
    ASSERT_(!map.set_keyframe_metadata("b", {{0, value(12)}}, true));
  }

  // One comment that cannot be merged does not lose the map; a key the
  // front end wrote is kept; no simplemap output: no wait
  {
    const std::string f = dir + "/bad_comment.simplemap";
    auto m = make_mapper("  output_simplemap: \"" + f + "\"\n");
    for (int i = 0; i < 3; i++) {
      mola::SharedKeyframeMap::KeyframeInsertRequest req;
      req.timestamp = at(i);
      req.source_frame_id = "lidar_odom_kf";
      req.pose_in_source.mean = CPose3D(i, 0, 0, 0, 0, 0);
      req.pose_in_source.cov.setDiagonal(1e-6);
      auto c = mrpt::obs::CObservationComment::Create();
      c->timestamp = at(i);
      c->sensorLabel = "metadata";
      c->text = i == 1 ? "- not\n- a map\n" : "front: 1\n";
      req.observations.insert(c);
      ASSERT_(m->requestInsertKeyframe(req).has_value());
    }
    mola::SharedKeyframeMap & map = *m;
    ASSERT_(map.set_keyframe_metadata("c", {{0, value(7)}, {1, value(7)}, {2, value(7)}}, true));
    ASSERT_(map.set_keyframe_metadata("front", {{0, value(9)}}, true));
    m->finalize();
    ASSERT_EQUAL_(savedValue(f, 0, "c").value(), 7);
    ASSERT_EQUAL_(savedValue(f, 0, "front").value(), 1);
    ASSERT_EQUAL_(savedValue(f, 2, "c").value(), 7);
    mrpt::maps::CSimpleMap sm;
    ASSERT_(sm.loadFromFile(f));
    ASSERT_EQUAL_(
      mp2p_icp::find_keyframe_metadata_obs(*sm.get(1).sf)->text, std::string("- not\n- a map\n"));

    auto noOutput = make_mapper("  keyframe_metadata_timeout: 60\n");
    insert_keyframe(*noOutput, 0, CPose3D());
    ASSERT_(noOutput->set_keyframe_metadata("d", {}, false));
    ASSERT_LT_(seconds([&] { noOutput->finalize(); }), 10.0);
  }
  mrpt::system::deleteFilesInDirectory(dir, true);
  std::cout << "Keyframe metadata contract   OK\n";
}
#endif

/** Wheel odometry increments between keyframes: keyframes ahead of the readings
 *  wait for them, in order; duplicated or unordered readings are ignored; gaps
 *  leave no increment; a long standstill without keyframes keeps the readings
 *  the next increment needs. */
void test_wheel_odometry_attachment()
{
  const auto dir = std::filesystem::temp_directory_path() /
                   ("mola_mapper_test_ingestion_" + std::to_string(std::random_device{}()));
  std::filesystem::create_directories(dir);
  const std::string prefix = (dir / "graph").string();
  auto m = make_mapper(
    "  wheel_odom_sensor_labels_re: \"odom\"\n"
    "  wheel_odom_max_gap: 0.5\n"
    "  output_graph_input: \"" +
    prefix + "\"\n");
  const auto odo = [&](double t, double x) {
    auto o = mrpt::obs::CObservationOdometry::Create();
    o->sensorLabel = "odom";
    o->timestamp = at(t);
    o->odometry = mrpt::poses::CPose2D(x, 0, 0);
    m->onNewObservation(o);
  };
  const auto kf = [&](double t, double x) { insert_keyframe(*m, t, CPose3D(x, 0, 0, 0, 0, 0)); };

  for (int i = 0; i <= 10; i++) {
    odo(0.1 * i, 0.1 * i);
  }
  kf(0.05, 0.05);
  kf(0.55, 0.55);  // 0.5
  kf(1.25, 1.25);  // waits: the readings reach 1.0
  kf(1.45, 1.45);  // waits behind it
  odo(1.2, 1.2);
  odo(1.2, 99.0);   // same stamp: ignored
  odo(1.15, 99.0);  // older: ignored
  odo(1.3, 1.3);    // keyframe at 1.25: 0.7
  odo(2.5, 2.5);    // a 1.2 s gap: none for the keyframe at 1.45
  kf(2.6, 2.6);     // starts inside the gap: none
  odo(2.7, 2.7);
  kf(2.65, 2.65);  // 0.05
  // Standing still for longer than the readings are normally kept:
  for (int i = 0; i <= 972; i++) {  // up to 100.0 s
    odo(2.8 + 0.1 * i, 2.7);
  }
  odo(100.1, 2.8);
  kf(100.05, 2.75);  // 2.75 - 2.65
  m->finalize();

  const auto in = mola::mapper::load_global_graph_input(prefix);
  std::filesystem::remove_all(dir);
  const std::vector<double> expected = {-1, 0.5, 0.7, -1, -1, 0.05, 0.1};
  ASSERT_EQUAL_(in.keyframes.size(), expected.size());
  for (std::size_t i = 0; i < expected.size(); i++) {
    const auto & w = in.keyframes[i].wheel_odom_from_prev;
    ASSERTMSG_(w.has_value() == (expected[i] >= 0), mrpt::format("keyframe %zu", i));
    if (w) {
      ASSERT_NEAR_(w->x, expected[i], 1e-9);
    }
  }
  std::cout << "Wheel odometry attachment   OK\n";
}

void test_loop_odometry_limits_loaded()
{
  auto m = make_mapper(
    "  loop_closure_odometry_check: false\n"
    "  loop_closure_odometry_limits:\n"
    "    max_xyz: 3.0\n"
    "    max_xyz_per_m: 0.2\n"
    "    max_z: 1.5\n"
    "    max_z_per_m: 0.01\n"
    "    max_path_per_extent: 3.0\n");
  const auto & p = m->parameters();
  ASSERT_(!p.loop_closure_odometry_check);
  ASSERT_NEAR_(p.loop_closure_odometry_limits.max_xyz, 3.0, 1e-12);
  ASSERT_NEAR_(p.loop_closure_odometry_limits.max_xyz_per_m, 0.2, 1e-12);
  ASSERT_NEAR_(p.loop_closure_odometry_limits.max_z, 1.5, 1e-12);
  ASSERT_NEAR_(p.loop_closure_odometry_limits.max_z_per_m, 0.01, 1e-12);
  ASSERT_NEAR_(p.loop_closure_odometry_limits.max_path_per_extent, 3.0, 1e-12);
  ASSERT_NEAR_(p.loop_closure_odometry_limits.max_ang_deg, 5.0, 1e-12);  // default kept
  std::cout << "Loop odometry limits loaded   OK\n";
}

void test_unknown_robust_kernel_rejected_at_start()
{
  bool thrown = false;
  try {
    auto m = make_mapper("  graph:\n    gnss_robust_kernel: \"cauchyy\"\n");
  } catch (const std::exception &) {
    thrown = true;
  }
  ASSERT_(thrown);
  thrown = false;
  try {
    auto m = make_mapper("  graph:\n    wheel_odom_chain_robust_kernel: \"cauchyy\"\n");
  } catch (const std::exception &) {
    thrown = true;
  }
  ASSERT_(thrown);
  auto m = make_mapper("  graph:\n    wheel_odom_robust_kernel: \"\"\n");
  ASSERT_EQUAL_(m->parameters().graph.wheel_odom_robust_kernel, std::string("none"));
  std::cout << "Unknown robust kernel rejected   OK\n";
}

}  // namespace

int main()
{
  try {
    test_gnss_attachment();
    test_image_attachment();
    test_gravity_from_a_single_imu();
    test_gravity_when_imu_arrives_late();
    test_gyro_rotation_in_vehicle_frame();
    test_outputs_survive_a_failing_one();
    test_unknown_robust_kernel_rejected_at_start();
    test_loop_odometry_limits_loaded();
    test_wheel_odometry_attachment();
#if defined(MOLA_KERNEL_SHARED_KEYFRAME_MAP_HAS_SNAPSHOT)
    test_keyframe_map_snapshot();
#endif
#if defined(MOLA_MAPPER_HAS_KEYFRAME_METADATA)
    test_keyframe_metadata();
    test_keyframe_metadata_contract();
#endif
    std::cout << "All tests passed.\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
}
