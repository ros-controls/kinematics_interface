^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package kinematics_interface_pinocchio
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.4.4 (2026-12-17)
------------------
* Do not link the Pinocchio plugin library into its test (`#367 <https://github.com/ros-controls/kinematics_interface/issues/367>`_)
* Take one position per continuous joint in the Pinocchio plugin (`#350 <https://github.com/ros-controls/kinematics_interface/issues/350>`_)
* Clear the Pinocchio Jacobian before computing it for a frame (`#361 <https://github.com/ros-controls/kinematics_interface/issues/361>`_)
* Add recursive mutex to KDL and Pinocchio plugins (`#340 <https://github.com/ros-controls/kinematics_interface/issues/340>`_)
* Contributors: Christoph Fröhlich, Rahul Seervi, Sai Kishor Kothakota

2.4.3 (2026-11-01)
------------------
* Fix swap in kinematic chain (`#319 <https://github.com/ros-controls/kinematics_interface/issues/319>`_)
* Fix frame inconsistencies in pinocchio plugin (`#304 <https://github.com/ros-controls/kinematics_interface/issues/304>`_)
* Contributors: Christoph Fröhlich, Saif Sidhik

2.4.2 (2026-05-14)
------------------

2.4.1 (2026-05-13)
------------------
* Fix deprecated `frame` member of pinocchio (`#280 <https://github.com/ros-controls/kinematics_interface/issues/280>`_)
* Bump C++ version to C++20 (`#259 <https://github.com/ros-controls/kinematics_interface/issues/259>`_)
* Contributors: Christoph Fröhlich

2.4.0 (2025-12-06)
------------------
* Add pinocchio plugin (`#199 <https://github.com/ros-controls/kinematics_interface/issues/199>`_)
* Contributors: Christoph Fröhlich

0.0.2 (2025-06-28)
------------------
* fixes to adapt to upstream changes in kinematics_interface
* Contributors: David V. Lu, Saif Sidhik

0.0.1 (2024-08-05)
------------------
* create a pinocchio kinematics plugin following ros2 kinematics_interface format
* Contributors: Saif Sidhik
