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
 * @file   DataTimeSchedule.h
 * @brief  Loop closure scans and solves at fixed periods of data time.
 * @author Jose Luis Blanco Claraco
 * @date   2026
 */
#pragma once

#include <mrpt/core/Clock.h>
#include <mrpt/system/datetime.h>

#include <algorithm>
#include <optional>

namespace mola::mapper
{
/** When the loop closure scans and the solves are due, as the mapper threads
 *  run them, but at fixed periods of data time (keyframe stamps) instead of
 *  wall-clock time, so the result depends only on the input. The schedule
 *  starts at the first keyframe: other readings may come from other clocks, or
 *  long before. Used by replay_mapper_input(), and by the mapper itself with
 *  Parameters::data_time_schedule.
 *
 * \ingroup mola_mapper_grp
 */
class DataTimeSchedule
{
public:
  /** Periods in seconds of data time. The loop closure one is at least 0.1 s,
   *  as in the loop closure thread. */
  DataTimeSchedule(bool loopClosure, double loopClosurePeriod, double solvePeriod)
  : loop_closure_(loopClosure),
    loop_closure_period_(std::max(0.1, loopClosurePeriod)),
    solve_period_(solvePeriod)
  {
  }

  /// What to run after a keyframe, in this order.
  struct Steps
  {
    bool scan = false;   ///< A loop closure scan (incremental, unless one is due in full)
    bool solve = false;  ///< Then a solve of the global graph
  };

  /// The steps due after a new keyframe stamped `t`.
  [[nodiscard]] Steps on_keyframe(const mrpt::Clock::time_point & t)
  {
    if (!last_scan_) {
      last_scan_ = t;
      last_solve_ = t;
    }
    Steps s;
    if (loop_closure_ && mrpt::system::timeDifference(*last_scan_, t) >= loop_closure_period_) {
      last_scan_ = t;
      s.scan = true;
    }
    if (mrpt::system::timeDifference(*last_solve_, t) >= solve_period_) {
      last_solve_ = t;
      s.solve = true;
    }
    return s;
  }

private:
  bool loop_closure_;
  double loop_closure_period_;
  double solve_period_;
  std::optional<mrpt::Clock::time_point> last_scan_;
  std::optional<mrpt::Clock::time_point> last_solve_;
};

}  // namespace mola::mapper
