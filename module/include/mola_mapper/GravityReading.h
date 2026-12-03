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
 * @file   GravityReading.h
 * @brief  The gravity direction at a keyframe, from accelerometer readings.
 * @author Jose Luis Blanco Claraco
 * @date   2026
 */
#pragma once

#include <mrpt/core/Clock.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/poses/CPose3D.h>

#include <cstddef>
#include <deque>
#include <optional>
#include <vector>

namespace mola::mapper
{
/** One accelerometer reading (sensor frame) [m/s^2]. */
struct AccSample
{
  mrpt::Clock::time_point stamp;
  mrpt::math::TVector3D acc;
};

/** A vehicle pose of the front end chain (odometry frame). */
struct ChainPose
{
  mrpt::Clock::time_point stamp;
  mrpt::poses::CPose3D pose;
};

struct GravityReadingParams
{
  double window = 1.0;          ///< [s]
  std::size_t min_samples = 10;
  /** Removes the vehicle motion: each reading is rotated into the keyframe
   *  frame with the chain rotation, and the mean vehicle acceleration over the
   *  window (from the chain velocities) is subtracted. Without it, the mean is
   *  the raw one, off by the vehicle acceleration (about 1 deg per 0.17 m/s^2). */
  bool motion_compensation = true;
  /** Quasi-static gate: no reading when the mean vehicle acceleration over the
   *  window (from the chain) is above this [m/s^2]. 0: off. */
  double max_vehicle_accel = 0;
  /// With motion compensation: false removes only the rotation (long windows).
  bool remove_accel = true;
};

/** The mean specific force at the last pose of `chain` (the keyframe), in the
 *  sensor frame (`sensorPose` on the vehicle), from the readings in the `window`
 *  before it: the direction of gravity, as an accelerometer at rest reads it.
 *
 *  `chain` holds the keyframe poses of one front end, sorted by time, the
 *  keyframe last. With motion compensation, the window spans the midpoints of
 *  the chain intervals (where their mean velocities are known), so it ends half
 *  an interval before the keyframe and is at least one interval long. With
 *  fewer than three chain poses there is no acceleration to remove: the raw mean
 *  is returned. Returns nothing with fewer than `min_samples` readings.
 */
[[nodiscard]] std::optional<mrpt::math::TVector3D> gravity_reading(
  const std::deque<AccSample> & samples, const std::vector<ChainPose> & chain,
  const mrpt::poses::CPose3D & sensorPose, const GravityReadingParams & params);

}  // namespace mola::mapper
