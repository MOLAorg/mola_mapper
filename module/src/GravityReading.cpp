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
 * @file   GravityReading.cpp
 * @brief  The gravity direction at a keyframe, from accelerometer readings.
 * @author Jose Luis Blanco Claraco
 * @date   2026
 */

#include <mola_mapper/GravityReading.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/poses/Lie/SO.h>

#include <Eigen/Dense>
#include <algorithm>
#include <chrono>

namespace mola::mapper
{
namespace
{
/// [s], from the clock ticks.
double seconds_between(const mrpt::Clock::time_point & a, const mrpt::Clock::time_point & b)
{
  return std::chrono::duration<double>(b - a).count();
}

/// Mean of the readings in [t0, t1], or nothing with fewer than minSamples.
std::optional<mrpt::math::TVector3D> raw_mean(
  const std::deque<AccSample> & samples, const mrpt::Clock::time_point & t0,
  const mrpt::Clock::time_point & t1, std::size_t minSamples)
{
  mrpt::math::TVector3D sum(0, 0, 0);
  std::size_t n = 0;
  for (const auto & s : samples) {
    if (s.stamp >= t0 && s.stamp <= t1) {
      sum += s.acc;
      n++;
    }
  }
  if (n == 0 || n < minSamples) {
    return std::nullopt;
  }
  const double dn = static_cast<double>(n);
  return mrpt::math::TVector3D(sum.x / dn, sum.y / dn, sum.z / dn);
}

mrpt::math::CMatrixDouble33 rotation_at(
  const std::vector<ChainPose> & chain, const mrpt::Clock::time_point & t)
{
  // The pose interval holding t (the chain covers it, see the caller):
  const auto it = std::upper_bound(
    chain.begin(), chain.end(), t,
    [](const mrpt::Clock::time_point & a, const ChainPose & p) { return a < p.stamp; });
  if (it == chain.begin()) {
    return chain.front().pose.getRotationMatrix();
  }
  if (it == chain.end()) {
    return chain.back().pose.getRotationMatrix();
  }
  const auto & a = *(it - 1);
  const auto & b = *it;
  const double span = seconds_between(a.stamp, b.stamp);
  const double u = span > 0 ? seconds_between(a.stamp, t) / span : 0.0;
  const auto Ra = a.pose.getRotationMatrix();
  const mrpt::math::CMatrixDouble33 dR(Ra.asEigen().transpose() * b.pose.getRotationMatrix().asEigen());
  auto w = mrpt::poses::Lie::SO<3>::log(dR);
  for (int k = 0; k < 3; k++) {
    w[k] *= u;
  }
  return mrpt::math::CMatrixDouble33(Ra.asEigen() * mrpt::poses::Lie::SO<3>::exp(w).asEigen());
}
}  // namespace

std::optional<mrpt::math::TVector3D> gravity_reading(
  const std::deque<AccSample> & samples, const std::vector<ChainPose> & chain,
  const mrpt::poses::CPose3D & sensorPose, const GravityReadingParams & params)
{
  if (chain.empty()) {
    return std::nullopt;
  }
  const auto tk = chain.back().stamp;
  const auto rawWindow = [&]() {
    const auto t0 = tk - std::chrono::duration_cast<mrpt::Clock::duration>(
                           std::chrono::duration<double>(params.window));
    return raw_mean(samples, t0, tk, params.min_samples);
  };
  const std::size_t n = chain.size();
  const bool gated = params.max_vehicle_accel > 0;
  if ((!params.motion_compensation && !gated) || n < 3) {
    return gated ? std::nullopt : rawWindow();
  }

  // Interval j joins chain poses j-1 and j: its midpoint, and its mean velocity
  // there (second order accurate).
  const auto mid = [&](std::size_t j) {
    return chain[j - 1].stamp + (chain[j].stamp - chain[j - 1].stamp) / 2;
  };
  const auto velocity = [&](std::size_t j) {
    const double dt = seconds_between(chain[j - 1].stamp, chain[j].stamp);
    const auto d = chain[j].pose.translation() - chain[j - 1].pose.translation();
    return dt > 0 ? mrpt::math::TVector3D(d.x, d.y, d.z) * (1.0 / dt)
                  : mrpt::math::TVector3D(0, 0, 0);
  };

  // From the earliest interval at least `window` before the last one (or the
  // first interval, if the chain is shorter) to the last one:
  const std::size_t jb = n - 1;
  std::size_t ja = 1;
  for (std::size_t j = jb - 1; j >= 1; j--) {
    if (seconds_between(mid(j), mid(jb)) >= params.window) {
      ja = j;
      break;
    }
  }
  const auto ta = mid(ja);
  const auto tb = mid(jb);
  const double T = seconds_between(ta, tb);
  if (!(T > 0)) {
    return gated ? std::nullopt : rawWindow();
  }
  const auto a = (velocity(jb) - velocity(ja)) * (1.0 / T);
  if (gated && a.norm() > params.max_vehicle_accel) {
    return std::nullopt;
  }
  if (!params.motion_compensation) {
    return rawWindow();
  }

  // Mean specific force over [ta, tb], each reading rotated into the vehicle
  // frame of the keyframe:
  const auto RkT = chain.back().pose.getRotationMatrix().asEigen().transpose().eval();
  const auto Rvs = sensorPose.getRotationMatrix().asEigen().eval();
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  std::size_t count = 0;
  for (const auto & s : samples) {
    if (s.stamp < ta || s.stamp > tb) {
      continue;
    }
    const Eigen::Vector3d f(s.acc.x, s.acc.y, s.acc.z);
    sum += RkT * rotation_at(chain, s.stamp).asEigen() * Rvs * f;
    count++;
  }
  if (count == 0 || count < params.min_samples) {
    return rawWindow();
  }
  Eigen::Vector3d g = sum / static_cast<double>(count);
  if (params.remove_accel) {
    g -= RkT * Eigen::Vector3d(a.x, a.y, a.z);
  }
  // Back to the sensor frame:
  const Eigen::Vector3d gs = Rvs.transpose() * g;
  return mrpt::math::TVector3D(gs.x(), gs.y(), gs.z());
}

}  // namespace mola::mapper
