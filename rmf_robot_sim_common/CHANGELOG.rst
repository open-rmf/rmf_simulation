^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package rmf\_robot\_sim\_common
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.8.2 (2026-12-11)
------------------
* Check for obstacles in the direction a reversing slotcar moves (`#182 <https://github.com/open-rmf/rmf_simulation/issues/182>`_)
* Link slotcar_common to rmf_robot_sim_utils (`#174 <https://github.com/open-rmf/rmf_simulation/issues/174>`_)
* Contributors: AntonHansel, HappySamuel

2.8.1 (2026-11-18)
------------------
* Read graph_index and look_ahead as uint64_t (`#175 <https://github.com/open-rmf/rmf_simulation/issues/175>`_)
  ReadonlyCommon::read_sdf() reads both values with Get<std::size_t>().
  sdformat keeps parameter values in a std::variant whose 64-bit
  unsigned type is uint64_t. That is std::size_t on Linux, but on macOS
  uint64_t is unsigned long long, and libc++ fails to compile the call
  ("type not found in type list"). Read uint64_t and cast to std::size_t.
* bump cmake version (`#171 <https://github.com/open-rmf/rmf_simulation/issues/171>`_)
* Contributors: Aaron Chong, AntonHansel

2.8.0 (2026-09-25)
------------------
* Fix deprecation warning and error on rolling (`#166 <https://github.com/open-rmf/rmf_simulation/issues/166>`_)
* Contributors: Luca Della Vedova

2.7.0 (2026-06-17)
------------------
* feat: publish collision string message during emergency stop (Resolves `#159 <https://github.com/open-rmf/rmf_simulation/issues/159>`_) (`#160 <https://github.com/open-rmf/rmf_simulation/issues/160>`_)
  Implemented feature
  This PR introduces a ROS 2 publisher to broadcast collision events, enabling automated CI and QA scripts to detect when simulated robots enter an emergency stop state.
  Resolves: `#159 <https://github.com/open-rmf/rmf_simulation/issues/159>`_
  # Implementation description
  To allow external testing scripts (such as those needed for rmf_ros2`#504 <https://github.com/open-rmf/rmf_simulation/issues/504>`_) to detect simulation level collisions, the following approach was taken:
  In slotcar_common.cpp, modified the emergency_stop() method. When need_to_stop evaluates to true (indicating the robot is too close to an obstacle based on stop_distance and stop_radius), the node publishes a string containing the _model_name. This ensures test scripts can identify exactly which robot triggered the collision state.
  ---------
  Co-authored-by: Grey <greyxmike@gmail.com>
* Fix heading check in compute_change_in_rotation for slotcar (`#162 <https://github.com/open-rmf/rmf_simulation/issues/162>`_)
* Contributors: Aditya Pachauri, kj

2.6.1 (2025-11-17)
------------------
* Fix reverse drive for slotcar (`#150 <https://github.com/open-rmf/rmf_simulation/issues/150>`_)
* Migrate to target_link_libraries (`#147 <https://github.com/open-rmf/rmf_simulation/issues/147>`_)
* Rotate directly towards the immediate target (`#149 <https://github.com/open-rmf/rmf_simulation/issues/149>`_)
* Contributors: Grey, Luca Della Vedova

2.6.0 (2025-06-09)
------------------
* Use a world plugin for chargers registration (`#146 <https://github.com/open-rmf/rmf_simulation/issues/146>`_)
* Contributors: Luca Della Vedova

2.5.0 (2025-05-09)
------------------
* Remove unused code from slotcar / readonly (`#140 <https://github.com/open-rmf/rmf_simulation/issues/140>`_)
* Port dispenser/ingestor common code to TeleportDispenser and TeleportIngestor (`#139 <https://github.com/open-rmf/rmf_simulation/issues/139>`_)
* Contributors: Luca Della Vedova, Xiyu

2.4.1 (2024-11-13)
------------------
* Enable cart attachment in slotcar (`#120 <https://github.com/open-rmf/rmf_simulation/issues/120>`_)
* Contributors: Luca Della Vedova, Xiyu

2.4.0 (2024-06-12)
------------------

2.3.1 (2024-06-12)
------------------

2.3.0 (2024-06-01)
------------------
* Port outdated actions to Noble (`#122 <https://github.com/open-rmf/rmf_simulation/pull/122>`_)
* Explicitly specify all qos depth (`#116 <https://github.com/open-rmf/rmf_simulation/pull/116>`_)
* Contributors: Luca Della Vedova, Teo Koon Peng

2.2.2 (2023-12-20)
------------------
* Sanitize node names to avoid plugin exceptions (`#110 <https://github.com/open-rmf/rmf_simulation/pull/110>`_)
* Contributors: Luca Della Vedova

2.2.1 (2023-06-30)
------------------

2.2.0 (2023-06-08)
------------------

2.1.0 (2023-06-06)
------------------
* Switch to rst changelogs (`#101 <https://github.com/open-rmf/rmf_simulation/pull/101>`_)
* Fix eigen not found when building rpm (`#102 <https://github.com/open-rmf/rmf_simulation/pull/102>`_)
* Fix library linking (`#97 <https://github.com/open-rmf/rmf_simulation/pull/97>`_)
* Contributors: Esteban Martinena Guerrero, Grey, Yadunund

2.0.0 (2022-10-04)
------------------
* Fix spurious emergency stop behavior when robot is moving backwards (`#82 <https://github.com/open-rmf/rmf\_simulation/pull/82>`_)
* Reduce terminal printouts from slotcar (`#73 <https://github.com/open-rmf/rmf_simulation/pull/73>`_)
* Change to use a pure pursuit controller for ackermann vehicles (`#71 <https://github.com/open-rmf/rmf_simulation/pull/71>`_)
* Update robot's current level only after the lift has finished moving (`#64 <https://github.com/open-rmf/rmf_simulation/pull/64>`_)
* Make ackermann vehicles standardized with RMF stack (`#49 <https://github.com/open-rmf/rmf_simulation/pull/49>`_)
* Change parameter tag from holonomic to steering (`#46 <https://github.com/open-rmf/rmf_simulation/pull/46>`_)
* Contributors: Grey, Luca Della Vedova, Marco A. Gutiérrez, Morgan Quigley, Yadunund, chianfern, ddengster

1.3.0 (2021-09-01)
------------------
* support reversible slotcar (`#38 <https://github.com/open-rmf/rmf_simulation/pull/38>`_)
* Nonholonomic slotcar turning fixes, add turning multiplier offset parameter, rename compute\_ds variables (`#41 <https://github.com/open-rmf/rmf_simulation/pull/41>`_)
* Support nonholonomic movement for slotcar (`#33 <https://github.com/open-rmf/rmf_simulation/pull/33>`_)
* Fix/dependencies (`#26 <https://github.com/open-rmf/rmf_simulation/pull/26>`_)
* Changes and corrections to support ROS 2 Galactic (`#23 <https://github.com/open-rmf/rmf_simulation/pull/23>`_)
* Start using ros-tooling for build and test workflow, added coverage, tsan (`#14 <https://github.com/open-rmf/rmf_simulation/pull/14>`_)
* Add quality declaration documents (`#1 <https://github.com/open-rmf/rmf_simulation/pull/1>`_)
* Do not drain battery when robot is in the vicinity of the charger (`#18 <https://github.com/open-rmf/rmf_simulation/pull/18>`_)
* Skip RobotState if level\_name is empty (`#16 <https://github.com/open-rmf/rmf_simulation/pull/16>`_)
* Log as debug (`#12 <https://github.com/open-rmf/rmf_simulation/pull/12>`_)
* Add build and style actions (`#11 <https://github.com/open-rmf/rmf_simulation/pull/11>`_)
* Slotcar plugin package move and utils cleanup (`#5 <https://github.com/open-rmf/rmf_simulation/pull/5>`_)
* account for renaming from building\_map\_msgs to rmf\_building\_map\_msgs (`#3 <https://github.com/open-rmf/rmf_simulation/pull/3>`_)
* Package Renames (`#2 <https://github.com/open-rmf/rmf_simulation/pull/2>`_)
* Contributors: Aaron Chong, Charayaphan Nakorn Boon Han, Geoffrey Biggs, Luca Della Vedova, Marco A. Gutiérrez, Yadunund, chianfern, ddengster
