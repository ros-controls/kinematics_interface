^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package kinematics_interface
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

1.7.3 (2026-12-17)
------------------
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
* Add missing dependency on rclcpp (backport `#289 <https://github.com/ros-controls/kinematics_interface/issues/289>`_) (`#296 <https://github.com/ros-controls/kinematics_interface/issues/296>`_)
* Contributors: mergify[bot]

1.7.0 (2025-12-06)
------------------
* Add a test template for plugin implementations (backport `#211 <https://github.com/ros-controls/kinematics_interface/issues/211>`_) (`#223 <https://github.com/ros-controls/kinematics_interface/issues/223>`_)
* Refactor and extend tests (backport `#210 <https://github.com/ros-controls/kinematics_interface/issues/210>`_) (`#219 <https://github.com/ros-controls/kinematics_interface/issues/219>`_)
* Update maintainers (backport `#198 <https://github.com/ros-controls/kinematics_interface/issues/198>`_) (`#201 <https://github.com/ros-controls/kinematics_interface/issues/201>`_)
* Contributors: mergify[bot]

1.6.0 (2025-10-02)
------------------
* Add backward_ros (backport `#190 <https://github.com/ros-controls/kinematics_interface/issues/190>`_) (`#193 <https://github.com/ros-controls/kinematics_interface/issues/193>`_)
* Contributors: mergify[bot]

1.5.0 (2025-08-27)
------------------
* Remove remnant of visibility control (backport `#170 <https://github.com/ros-controls/kinematics_interface/issues/170>`_) (`#171 <https://github.com/ros-controls/kinematics_interface/issues/171>`_)
* Pass Eigen3 to ament_export_dependencies (backport `#165 <https://github.com/ros-controls/kinematics_interface/issues/165>`_) (`#166 <https://github.com/ros-controls/kinematics_interface/issues/166>`_)
* Contributors: Silvio Traversaro

1.4.0 (2025-05-23)
------------------
* [kilted] Update deprecated call to ament_target_dependencies (backport `#138 <https://github.com/ros-controls/kinematics_interface/issues/138>`_) (`#142 <https://github.com/ros-controls/kinematics_interface/issues/142>`_)
* Use ros2_control_cmake (backport `#118 <https://github.com/ros-controls/kinematics_interface/issues/118>`_) (`#119 <https://github.com/ros-controls/kinematics_interface/issues/119>`_)
* Contributors: mergify[bot]

1.3.0 (2025-03-11)
------------------
* Remove visibility boilerplate code (`#101 <https://github.com/ros-controls/kinematics_interface/issues/101>`_)
* Calculate Jacobian Inverse (`#92 <https://github.com/ros-controls/kinematics_interface/issues/92>`_)
* Contributors: Christoph Fröhlich, francesco-donofrio

1.2.1 (2024-11-11)
------------------

1.2.0 (2024-11-05)
------------------
* API changes to support robot description (`#83 <https://github.com/ros-controls/kinematics_interface/issues/83>`_)
* Contributors: Dr. Denis

1.1.0 (2024-05-20)
------------------
* Use CMake targets for eigen (`#50 <https://github.com/ros-controls/kinematics_interface/issues/50>`_)
* Contributors: Christoph Fröhlich

1.0.0 (2023-11-16)
------------------
* Use a dynamic library instead of header-only (`#21 <https://github.com/ros-controls/kinematics_interface/issues/21>`_)
* Contributors: Thibault Poignonec

0.1.0 (2023-01-27)
------------------
* Fix overriding of install (`#13 <https://github.com/ros-controls/kinematics_interface/issues/13>`_)
* [CI] Fix and update formatting workflow and hooks (`#14 <https://github.com/ros-controls/kinematics_interface/issues/14>`_)
* Contributors: Dr. Denis, Tyler Weaver

0.0.2 (2022-10-21)
------------------

0.0.1 (2022-10-11)
------------------
* Make formatting of comments unified and nice. (`#11 <https://github.com/ros-controls/kinematics_interface/issues/11>`_)
* Enable interface to use Eigen per default (`#6 <https://github.com/ros-controls/kinematics_interface/issues/6>`_)
* Add CI setup to the repository. (`#8 <https://github.com/ros-controls/kinematics_interface/issues/8>`_)
* Update CMakeFiles, correct deps and formatting. (`#10 <https://github.com/ros-controls/kinematics_interface/issues/10>`_)
* add pre-commit to repo (`#7 <https://github.com/ros-controls/kinematics_interface/issues/7>`_)
* Fix more indentations and alphabetize
* Update dependencies and maintainers
* Kinematics interface with KDL implementation
* change directory name and use header only interface
* changed plugin name to kinematics_interface_kdl/KDLKinematics
* add calculate_jacobian as new interface method
* added argument to specify which link the Jacobian is calculated with respect to
* made interface stateless, changed method name, fixed small bugs
* updated README and cleaned up code
* added KDL plugin for kinematics interface
* Contributors: Paul Gesel, Andy Zelenak, Bence Magyar, Denis Štogl
