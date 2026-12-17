^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package kinematics_interface_pinocchio
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.7.3 (2026-12-17)
------------------
* Do not link the Pinocchio plugin library into its test (backport `#367 <https://github.com/ros-controls/kinematics_interface/issues/367>`_) (`#370 <https://github.com/ros-controls/kinematics_interface/issues/370>`_)
* Take one position per continuous joint in the Pinocchio plugin (backport `#350 <https://github.com/ros-controls/kinematics_interface/issues/350>`_) (`#364 <https://github.com/ros-controls/kinematics_interface/issues/364>`_)
* Clear the Pinocchio Jacobian before computing it for a frame (backport `#361 <https://github.com/ros-controls/kinematics_interface/issues/361>`_) (`#363 <https://github.com/ros-controls/kinematics_interface/issues/363>`_)
* Add recursive mutex to KDL and Pinocchio plugins (backport `#340 <https://github.com/ros-controls/kinematics_interface/issues/340>`_) (`#356 <https://github.com/ros-controls/kinematics_interface/issues/356>`_)
* Contributors: mergify[bot]

1.7.2 (2026-11-01)
------------------
* Fix swap in kinematic chain (backport `#319 <https://github.com/ros-controls/kinematics_interface/issues/319>`_) (`#320 <https://github.com/ros-controls/kinematics_interface/issues/320>`_)
* Fix frame inconsistencies in pinocchio plugin (backport `#304 <https://github.com/ros-controls/kinematics_interface/issues/304>`_) (`#318 <https://github.com/ros-controls/kinematics_interface/issues/318>`_)
* Contributors: mergify[bot]

1.7.1 (2026-05-14)
------------------
* Fix deprecated `frame` member of pinocchio (backport `#280 <https://github.com/ros-controls/kinematics_interface/issues/280>`_) (`#288 <https://github.com/ros-controls/kinematics_interface/issues/288>`_)
* Contributors: mergify[bot]

1.7.0 (2025-12-06)
------------------
* Add pinocchio plugin (backport `#199 <https://github.com/ros-controls/kinematics_interface/issues/199>`_) (`#225 <https://github.com/ros-controls/kinematics_interface/issues/225>`_)
* Contributors: mergify[bot]

0.0.2 (2025-06-28)
------------------
* fixes to adapt to upstream changes in kinematics_interface
* Contributors: David V. Lu, Saif Sidhik

0.0.1 (2024-08-05)
------------------
* create a pinocchio kinematics plugin following ros2 kinematics_interface format
* Contributors: Saif Sidhik
