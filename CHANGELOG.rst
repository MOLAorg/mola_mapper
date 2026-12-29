^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mola_mapper
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.4.0 (2026-12-29)
------------------
* Merge pull request #50 from MOLAorg/feat/loop-limits-by-extent
  Loop odometry check: translation limits grow with the extent of the path
* Merge pull request #52 from MOLAorg/fix/kitti-launch-point-map
  KITTI launch: name the point map pipeline, as the other launch files do
* Merge pull request #51 from MOLAorg/fix/config-find-gtsam
  Installed config: find GTSAM, linked publicly
* Merge pull request #49 from MOLAorg/feat/data-time-schedule
  Reproducible runs under offline replay: scans and solves on data time
* Contributors: Jose Luis Blanco-Claraco

0.3.0 (2026-12-11)
------------------
* Loop closure: vertical and tilt limits against the odometry, on by default (`#45 <https://github.com/MOLAorg/mola_mapper/issues/45>`_)
* Loop closure ICP: anneal the pairing threshold down to its final value, never past the iteration limit (`#44 <https://github.com/MOLAorg/mola_mapper/issues/44>`_)
* Loop consistency: a tighter vertical limit that also compares loops further apart, and an angle limit that grows 0.01 deg/m of cycle path (`#45 <https://github.com/MOLAorg/mola_mapper/issues/45>`_, `#47 <https://github.com/MOLAorg/mola_mapper/issues/47>`_)
* Gravity factors only once the graph has loops or GNSS, 10 deg each (`#46 <https://github.com/MOLAorg/mola_mapper/issues/46>`_)
* Use mrpt::gtsam_wrappers directly: requires MRPT >= 3.6.2 (`#48 <https://github.com/MOLAorg/mola_mapper/issues/48>`_)
* Contributors: Jose Luis Blanco-Claraco

0.2.0 (2026-12-01)
------------------
* GNSS: readings with an RTK-grade reported accuracy get their own uncertainty floor, a Huber kernel and a more flexible odometry chain around them (gnss_rtk_* parameters), so they can correct a front end that slips. (`#36 <https://github.com/MOLAorg/mola_mapper/issues/36>`_)
* GNSS: Huber kernel for non-RTK readings (gnss_robust_kernel), and the height in a separate factor with its own floor and kernel (gnss_vertical_separate, on by default), so a wrong height is dropped without bending the trajectory. (`#37 <https://github.com/MOLAorg/mola_mapper/issues/37>`_)
* Loop closure: ambiguous BEV candidates are verified with ICP instead of skipped. (`#37 <https://github.com/MOLAorg/mola_mapper/issues/37>`_)
* Behavior change: local_map_corrections is off by default (MOLA_MAPPER_LOCAL_MAP_CORRECTIONS=true turns it on). (`#40 <https://github.com/MOLAorg/mola_mapper/issues/40>`_)
* Other modules can read the mapper keyframes, poses and pose updates (SharedKeyframeMap snapshot), and store per-keyframe metadata that goes into the saved simplemap (needs a recent mola_kernel, detected at build time). (`#41 <https://github.com/MOLAorg/mola_mapper/issues/41>`_)
* Launch files: optional live place partition module (MOLA_WITH_MAP_PARTITION, off by default; needs mola_map_partition). (`#43 <https://github.com/MOLAorg/mola_mapper/issues/43>`_)
* Build compatibility code for mola_kernel < 3.2.1 removed. (`#42 <https://github.com/MOLAorg/mola_mapper/issues/42>`_)
* Contributors: Jose Luis Blanco-Claraco

0.1.0 (2026-11-20)
------------------
* First release: mola_mapper as a global back end next to LIO and the state estimator: keyframe sink and batch global pose graph (odometry chain, loop closures, GNSS, gravity, gyroscope and wheel odometry factors).
* Loop closure detection with mola_sm_loop_closure (BEV global registration by default), odometry and pairwise consistency checks.
* Acts as a mola::LocalMapCorrectionSource, so front ends get corrected keyframe poses after loop closures.
* Attach up to three camera images to keyframes.
* GUI: keyframe graph in the visualizer, map from keyframe clouds, animated map corrections and scripted camera.
* mola-mapper-cli (offline mapping, record and bit-exact replay of the mapper input) and mola-mapper-reoptimize.
* Launchers: rosbag2 / ROS 1 bags, live ROS 2 topics, and datasets profiled in mola_lidar_odometry.
* Builds with MRPT 3.x and with Boost or non-Boost GTSAM.
* Contributors: Jose Luis Blanco-Claraco
