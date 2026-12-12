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
 * @file   test-data-time-schedule.cpp
 * @brief  Scans and solves on data time (DataTimeSchedule, and the mapper with
 *         data_time_schedule), and the gravity of the keyframes still waiting
 *         for IMU readings at the end of the input.
 */

#include <mola_mapper/DataTimeSchedule.h>
#include <mola_mapper/Mapper.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/obs/CObservationIMU.h>

#include <chrono>
#include <iostream>
#include <memory>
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
  loop_closure_enabled: false
  gnss_sensor_labels_re: ""
  imu_sensor_labels_re: "imu"
  imu_gravity_window: 1.0
  imu_gravity_min_samples: 10
)###") + extraParams;
  m->initialize(mrpt::containers::yaml::FromText(yaml));
  return m;
}

void insert_keyframe(mola::mapper::Mapper & m, double t)
{
  mola::SharedKeyframeMap::KeyframeInsertRequest req;
  req.timestamp = at(t);
  req.source_frame_id = "lidar_odom_kf";
  req.pose_in_source.mean = CPose3D(t, 0, 0, 0, 0, 0);
  req.pose_in_source.cov.setDiagonal(1e-6);
  ASSERT_(m.requestInsertKeyframe(req).has_value());
}

void feed_imu(mola::mapper::Mapper & m, double from, double to)
{
  for (double t = from; t <= to + 1e-9; t += 0.01) {
    auto o = mrpt::obs::CObservationIMU::Create();
    o->sensorLabel = "imu";
    o->timestamp = at(t);
    o->set(mrpt::obs::IMU_X_ACC, 0.0);
    o->set(mrpt::obs::IMU_Y_ACC, 0.0);
    o->set(mrpt::obs::IMU_Z_ACC, 9.81);
    m.onNewObservation(o);
  }
}

int count_gravity(const mola::mapper::Mapper & m)
{
  int n = 0;
  const auto sm = m.simple_map();
  for (const auto & o : *sm.begin()->sf) {
    if (std::dynamic_pointer_cast<mrpt::obs::CObservationIMU>(o)) {
      n++;
    }
  }
  return n;
}

/** Steps due from the first keyframe on, the scan one at least 0.1 s apart. */
void test_schedule()
{
  mola::mapper::DataTimeSchedule s(true, 2.0, 1.0);
  std::vector<std::pair<bool, bool>> got;
  for (const double t : {0.0, 0.5, 1.0, 1.5, 2.0, 2.2, 3.1, 4.0}) {
    const auto steps = s.on_keyframe(at(t));
    got.emplace_back(steps.scan, steps.solve);
  }
  const std::vector<std::pair<bool, bool>> expected = {
    {false, false}, {false, false}, {false, true}, {false, false},
    {true, true},   {false, false}, {false, true}, {true, false}};
  ASSERT_(got == expected);

  mola::mapper::DataTimeSchedule noLoops(false, 0.0, 0.0);
  const auto first = noLoops.on_keyframe(at(0.0));
  ASSERT_(!first.scan && first.solve);
  const auto second = noLoops.on_keyframe(at(0.05));
  ASSERT_(!second.scan && second.solve);
  std::cout << "Data time schedule   OK\n";
}

/** The mapper solves before the keyframe insertion returns, exactly when due,
 *  and starts no optimizer thread (it would have solved the pending data). */
void test_mapper_solves_on_data_time()
{
  auto m = make_mapper(R"###(  data_time_schedule: true
  enable_optimizer_thread: true
  optimizer_min_period: 1.0
)###");
  ASSERT_(!m->parameters().enable_optimizer_thread);
  ASSERT_(!m->parameters().enable_loop_closure_thread);

  const std::vector<std::pair<double, bool>> keyframes = {{0.0, true}, {0.5, true},  {1.0, false},
                                                          {1.4, true}, {2.0, false}, {2.9, true}};
  for (const auto & [t, pendingAfter] : keyframes) {
    insert_keyframe(*m, t);
    ASSERT_EQUAL_(m->solve_pending(), pendingAfter);
  }
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  ASSERT_(m->solve_pending());
  ASSERT_EQUAL_(m->keyframe_count(), keyframes.size());
  std::cout << "Mapper solves on data time   OK\n";
}

/** A keyframe whose IMU window got enough readings, but no reading after it,
 *  gets its gravity once the input ends. */
void test_gravity_at_end_of_input()
{
  for (const bool viaFinalize : {false, true}) {
#if !defined(MOLA_KERNEL_HAS_BUSY_STATUS_PROVIDER)
    if (!viaFinalize) {
      continue;
    }
#endif
    auto m = make_mapper("");
    feed_imu(*m, 0.0, 0.2);
    insert_keyframe(*m, 1.5);  // not enough readings in its window yet
    feed_imu(*m, 0.5, 1.4);    // enough now, but none after the keyframe
    ASSERT_EQUAL_(count_gravity(*m), 0);
    if (viaFinalize) {
      m->finalize();
    } else {
#if defined(MOLA_KERNEL_HAS_BUSY_STATUS_PROVIDER)
      m->onEndOfInput();
      m->onEndOfInput();  // may be called more than once
#endif
    }
    ASSERT_EQUAL_(count_gravity(*m), 1);
  }
  std::cout << "Gravity at the end of the input   OK\n";
}

}  // namespace

int main()
{
  try {
    test_schedule();
    test_mapper_solves_on_data_time();
    test_gravity_at_end_of_input();
    std::cout << "All tests passed.\n";
    return 0;
  } catch (const std::exception & e) {
    std::cerr << mrpt::exception_to_str(e) << "\n";
    return 1;
  }
}
