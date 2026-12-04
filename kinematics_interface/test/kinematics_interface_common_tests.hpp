// Copyright (c) 2022, PickNik, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.
//
/// \author: Paul Gesel, Christoph Froehlich

#ifndef KINEMATICS_INTERFACE_COMMON_TESTS_HPP_
#define KINEMATICS_INTERFACE_COMMON_TESTS_HPP_

#include <gmock/gmock.h>
#include <atomic>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "kinematics_interface/kinematics_interface.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp_lifecycle/lifecycle_node.hpp"
#include "ros2_control_test_assets/descriptions.hpp"

MATCHER_P2(MatrixNear, expected, tol, "Two matrices are approximately equal")
{
  return arg.isApprox(expected, tol);
}

template <typename PluginUnderTest>
class TestPlugin : public ::testing::Test
{
public:
  std::shared_ptr<pluginlib::ClassLoader<kinematics_interface::KinematicsInterface>> ik_loader_;
  std::shared_ptr<kinematics_interface::KinematicsInterface> ik_;
  std::shared_ptr<rclcpp_lifecycle::LifecycleNode> node_;
  std::string end_effector_ = "link2";
  // world -> base_joint(fixed) -> base_link
  //   -> joint1 -> link1 -> joint2 -> link2 -> joint3 -> link3
  std::string urdf_ = std::string(ros2_control_test_assets::urdf_head) +
                      std::string(ros2_control_test_assets::urdf_tail);

  void SetUp()
  {
    // init ros
    rclcpp::init(0, nullptr);
    node_ = std::make_shared<rclcpp_lifecycle::LifecycleNode>("test_node");
    std::string plugin_name = PluginUnderTest::Name();
    ik_loader_ =
      std::make_shared<pluginlib::ClassLoader<kinematics_interface::KinematicsInterface>>(
        "kinematics_interface", "kinematics_interface::KinematicsInterface");
    ik_ = std::unique_ptr<kinematics_interface::KinematicsInterface>(
      ik_loader_->createUnmanagedInstance(plugin_name));

    node_->declare_parameter("verbose", true);
    node_->declare_parameter("robot_description", urdf_);
    node_->declare_parameter("tip", end_effector_);
    node_->declare_parameter("base", std::string(""));

    PluginUnderTest::set_custom_node_parameters(node_);
  }

  void TearDown()
  {
    node_->shutdown();
    // shutdown ros
    rclcpp::shutdown();
  }

  /**
   * \brief Used for testing initialization from parameters.
   * Elsewhere, `urdf_` member is used.
  */

  void loadURDFParameter(const std::string & urdf)
  {
    rclcpp::Parameter param("robot_description", urdf);
    node_->set_parameter(param);
  }

  /**
   * \brief Used for testing initialization from parameters.
   * Elsewhere, `end_effector_` member is used.
  */
  void loadTipParameter(const std::string & tip)
  {
    rclcpp::Parameter param("tip", tip);
    node_->set_parameter(param);
    this->end_effector_ = tip;
  }

  /**
   * \brief Used for testing initialization from parameters.
   * Elsewhere, `""` is used.
  */
  void loadBaseParameter(const std::string & base)
  {
    rclcpp::Parameter param("base", base);
    node_->set_parameter(param);
  }

  /**
   * \brief `urdf_` with the type of the revolute joint `joint` changed to `type`.
  */
  std::string urdf_with_joint_type(const std::string & joint, const std::string & type)
  {
    const std::string revolute = "<joint name=\"" + joint + "\" type=\"revolute\">";
    std::string urdf = urdf_;
    const auto at = urdf.find(revolute);
    EXPECT_NE(at, std::string::npos);
    if (at != std::string::npos)
    {
      urdf.replace(at, revolute.size(), "<joint name=\"" + joint + "\" type=\"" + type + "\">");
    }
    return urdf;
  }
};

TYPED_TEST_SUITE_P(TestPlugin);

TYPED_TEST_P(TestPlugin, plugin_function_basic)
{
  this->loadTipParameter("link3");

  // initialize the plugin
  ASSERT_TRUE(this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));

  // calculate end effector transform
  auto pos = Eigen::VectorXd::Zero(3);
  Eigen::Isometry3d end_effector_transform;
  ASSERT_TRUE(
    this->ik_->calculate_link_transform(pos, this->end_effector_, end_effector_transform));

  // convert cartesian delta to joint delta
  kinematics_interface::Vector6d delta_x = kinematics_interface::Vector6d::Zero();
  delta_x[2] = 1;  // vz
  Eigen::VectorXd delta_theta = Eigen::VectorXd::Zero(3);
  ASSERT_TRUE(this->ik_->convert_cartesian_deltas_to_joint_deltas(
    pos, delta_x, this->end_effector_, delta_theta));

  // convert joint delta to cartesian delta
  kinematics_interface::Vector6d delta_x_est;
  ASSERT_TRUE(this->ik_->convert_joint_deltas_to_cartesian_deltas(
    pos, delta_theta, this->end_effector_, delta_x_est));

  // Ensure kinematics math is correct
  EXPECT_THAT(delta_x, MatrixNear(delta_x_est, 0.02));

  // calculate jacobian
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian = Eigen::Matrix<double, 6, 3>::Zero();
  ASSERT_TRUE(this->ik_->calculate_jacobian(pos, this->end_effector_, jacobian));

  // calculate jacobian inverse
  Eigen::Matrix<double, Eigen::Dynamic, 6> jacobian_inverse =
    jacobian.completeOrthogonalDecomposition().pseudoInverse();
  Eigen::Matrix<double, Eigen::Dynamic, 6> jacobian_inverse_est =
    Eigen::Matrix<double, 3, 6>::Zero();
  ASSERT_TRUE(
    this->ik_->calculate_jacobian_inverse(pos, this->end_effector_, jacobian_inverse_est));

  // ensure jacobian inverse math is correct
  EXPECT_THAT(jacobian_inverse, MatrixNear(jacobian_inverse_est, 0.02));
}

TYPED_TEST_P(TestPlugin, plugin_function_reduced_model_tip)
{
  // initialize the plugin
  ASSERT_TRUE(this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));

  // calculate end effector transform
  auto pos = Eigen::VectorXd::Zero(2);
  Eigen::Isometry3d end_effector_transform;
  ASSERT_TRUE(
    this->ik_->calculate_link_transform(pos, this->end_effector_, end_effector_transform));

  // convert cartesian delta to joint delta
  kinematics_interface::Vector6d delta_x = kinematics_interface::Vector6d::Zero();
  delta_x[2] = 1;  // vz
  Eigen::VectorXd delta_theta = Eigen::VectorXd::Zero(2);
  ASSERT_TRUE(this->ik_->convert_cartesian_deltas_to_joint_deltas(
    pos, delta_x, this->end_effector_, delta_theta));

  // convert joint delta to cartesian delta
  kinematics_interface::Vector6d delta_x_est;
  ASSERT_TRUE(this->ik_->convert_joint_deltas_to_cartesian_deltas(
    pos, delta_theta, this->end_effector_, delta_x_est));

  // Ensure kinematics math is correct
  EXPECT_THAT(delta_x, MatrixNear(delta_x_est, 0.02));

  // calculate jacobian
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian = Eigen::Matrix<double, 6, 2>::Zero();
  ASSERT_TRUE(this->ik_->calculate_jacobian(pos, this->end_effector_, jacobian));

  // calculate jacobian inverse
  Eigen::Matrix<double, Eigen::Dynamic, 6> jacobian_inverse =
    jacobian.completeOrthogonalDecomposition().pseudoInverse();
  Eigen::Matrix<double, Eigen::Dynamic, 6> jacobian_inverse_est =
    Eigen::Matrix<double, 2, 6>::Zero();
  ASSERT_TRUE(
    this->ik_->calculate_jacobian_inverse(pos, this->end_effector_, jacobian_inverse_est));

  // ensure jacobian inverse math is correct
  EXPECT_THAT(jacobian_inverse, MatrixNear(jacobian_inverse_est, 0.02));
}

TYPED_TEST_P(TestPlugin, plugin_function_reduced_model_base)
{
  this->loadBaseParameter("link1");
  this->loadTipParameter("link3");

  // initialize the plugin
  ASSERT_TRUE(this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));

  // calculate end effector transform
  auto pos = Eigen::VectorXd::Zero(2);
  Eigen::Isometry3d end_effector_transform;
  ASSERT_TRUE(
    this->ik_->calculate_link_transform(pos, this->end_effector_, end_effector_transform));

  // convert cartesian delta to joint delta
  kinematics_interface::Vector6d delta_x = kinematics_interface::Vector6d::Zero();
  delta_x[2] = 1;  // vz
  Eigen::VectorXd delta_theta = Eigen::VectorXd::Zero(2);
  ASSERT_TRUE(this->ik_->convert_cartesian_deltas_to_joint_deltas(
    pos, delta_x, this->end_effector_, delta_theta));

  // convert joint delta to cartesian delta
  kinematics_interface::Vector6d delta_x_est;
  ASSERT_TRUE(this->ik_->convert_joint_deltas_to_cartesian_deltas(
    pos, delta_theta, this->end_effector_, delta_x_est));

  // Ensure kinematics math is correct
  EXPECT_THAT(delta_x, MatrixNear(delta_x_est, 0.02));

  // calculate jacobian
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian = Eigen::Matrix<double, 6, 2>::Zero();
  ASSERT_TRUE(this->ik_->calculate_jacobian(pos, this->end_effector_, jacobian));

  // calculate jacobian inverse
  Eigen::Matrix<double, Eigen::Dynamic, 6> jacobian_inverse =
    jacobian.completeOrthogonalDecomposition().pseudoInverse();
  Eigen::Matrix<double, Eigen::Dynamic, 6> jacobian_inverse_est =
    Eigen::Matrix<double, 2, 6>::Zero();
  ASSERT_TRUE(
    this->ik_->calculate_jacobian_inverse(pos, this->end_effector_, jacobian_inverse_est));

  // ensure jacobian inverse math is correct
  EXPECT_THAT(jacobian_inverse, MatrixNear(jacobian_inverse_est, 0.02));
}

TYPED_TEST_P(TestPlugin, plugin_jacobian_and_transform_in_root_frame)
{
  // Regression test for https://github.com/ros-controls/kinematics_interface/issues/256:
  // "link1" is rotated by -90 deg about x with respect to the URDF world, so the Jacobian axes
  // and the link transform must be expressed in that chain-root frame, and not in the world
  // frame nor in the local frame of the tip.
  this->loadBaseParameter("link1");
  this->loadTipParameter("link3");

  // initialize the plugin
  ASSERT_TRUE(this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));

  Eigen::VectorXd pos(2);
  pos << 0.5, -0.3;

  // calculate jacobian
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian = Eigen::Matrix<double, 6, 2>::Zero();
  ASSERT_TRUE(this->ik_->calculate_jacobian(pos, this->end_effector_, jacobian));

  // reference point at the tip origin, axes expressed in the chain-root frame
  Eigen::Matrix<double, 6, 2> jacobian_est;
  jacobian_est << 0.0, 0.0,  // vx
    0.431483, 0.0,           // vy
    -0.789824, 0.0,          // vz
    1.0, 1.0,                // wx
    0.0, 0.0,                // wy
    0.0, 0.0;                // wz
  EXPECT_THAT(jacobian, MatrixNear(jacobian_est, 1e-4));

  // calculate link transform
  Eigen::Isometry3d end_effector_transform;
  ASSERT_TRUE(
    this->ik_->calculate_link_transform(pos, this->end_effector_, end_effector_transform));

  Eigen::Isometry3d end_effector_transform_est = Eigen::Isometry3d::Identity();
  end_effector_transform_est.linear() << 1.0, 0.0, 0.0, 0.0, -0.980067, 0.198669, 0.0, -0.198669,
    -0.980067;
  end_effector_transform_est.translation() << 0.0, -0.789824, 0.468517;
  EXPECT_THAT(
    end_effector_transform.matrix(), MatrixNear(end_effector_transform_est.matrix(), 1e-4));
}

TYPED_TEST_P(TestPlugin, plugin_swapped_base_tip_keeps_chain_consistent)
{
  // Regression test for swapped parameters: if tip is an ancestor of base,
  // initialization swaps them internally and must also keep the reduced-model
  // chain consistent with that swap.
  this->loadBaseParameter("link3");
  this->loadTipParameter("link1");

  // initialize the plugin
  ASSERT_TRUE(this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));

  Eigen::VectorXd pos(2);
  pos << 0.5, -0.3;

  // After the internal swap, the effective tip should be link3 and the chain should have 2 joints.
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian = Eigen::Matrix<double, 6, 2>::Zero();
  ASSERT_TRUE(this->ik_->calculate_jacobian(pos, "link3", jacobian));

  Eigen::Matrix<double, 6, 2> jacobian_est;
  jacobian_est << 0.0, 0.0,  // vx
    0.431483, 0.0,           // vy
    -0.789824, 0.0,          // vz
    1.0, 1.0,                // wx
    0.0, 0.0,                // wy
    0.0, 0.0;                // wz
  EXPECT_THAT(jacobian, MatrixNear(jacobian_est, 1e-4));

  Eigen::Isometry3d end_effector_transform;
  ASSERT_TRUE(this->ik_->calculate_link_transform(pos, "link3", end_effector_transform));

  Eigen::Isometry3d end_effector_transform_est = Eigen::Isometry3d::Identity();
  end_effector_transform_est.linear() << 1.0, 0.0, 0.0, 0.0, -0.980067, 0.198669, 0.0, -0.198669,
    -0.980067;
  end_effector_transform_est.translation() << 0.0, -0.789824, 0.468517;
  EXPECT_THAT(
    end_effector_transform.matrix(), MatrixNear(end_effector_transform_est.matrix(), 1e-4));
}

TYPED_TEST_P(TestPlugin, plugin_continuous_joint)
{
  // A continuous joint is an unlimited revolute joint: it takes one position and gives one
  // Jacobian column, so the results must match the revolute chain above.
  const std::string urdf = this->urdf_with_joint_type("joint2", "continuous");
  this->loadBaseParameter("link1");
  this->loadTipParameter("link3");

  // initialize the plugin
  ASSERT_TRUE(this->ik_->initialize(urdf, this->node_->get_node_parameters_interface(), ""));

  Eigen::VectorXd pos(2);
  pos << 0.5, -0.3;

  // calculate jacobian
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian = Eigen::Matrix<double, 6, 2>::Zero();
  ASSERT_TRUE(this->ik_->calculate_jacobian(pos, this->end_effector_, jacobian));

  Eigen::Matrix<double, 6, 2> jacobian_est;
  jacobian_est << 0.0, 0.0,  // vx
    0.431483, 0.0,           // vy
    -0.789824, 0.0,          // vz
    1.0, 1.0,                // wx
    0.0, 0.0,                // wy
    0.0, 0.0;                // wz
  EXPECT_THAT(jacobian, MatrixNear(jacobian_est, 1e-4));

  // calculate link transform
  Eigen::Isometry3d end_effector_transform;
  ASSERT_TRUE(
    this->ik_->calculate_link_transform(pos, this->end_effector_, end_effector_transform));

  Eigen::Isometry3d end_effector_transform_est = Eigen::Isometry3d::Identity();
  end_effector_transform_est.linear() << 1.0, 0.0, 0.0, 0.0, -0.980067, 0.198669, 0.0, -0.198669,
    -0.980067;
  end_effector_transform_est.translation() << 0.0, -0.789824, 0.468517;
  EXPECT_THAT(
    end_effector_transform.matrix(), MatrixNear(end_effector_transform_est.matrix(), 1e-4));

  // a joint delta maps to the cartesian delta the jacobian gives, and back
  Eigen::VectorXd delta_theta(2);
  delta_theta << 0.1, -0.2;
  kinematics_interface::Vector6d delta_x;
  ASSERT_TRUE(this->ik_->convert_joint_deltas_to_cartesian_deltas(
    pos, delta_theta, this->end_effector_, delta_x));
  EXPECT_THAT(delta_x, MatrixNear(jacobian_est * delta_theta, 1e-4));
  Eigen::VectorXd delta_theta_est = Eigen::VectorXd::Zero(2);
  ASSERT_TRUE(this->ik_->convert_cartesian_deltas_to_joint_deltas(
    pos, delta_x, this->end_effector_, delta_theta_est));
  EXPECT_THAT(delta_theta_est, MatrixNear(delta_theta, 0.02));
}

TYPED_TEST_P(TestPlugin, plugin_continuous_joint_outside_chain)
{
  // joint1 is above the chain from link1 to link3, so it is not part of the chain.
  // Whether it is continuous or revolute must not change the results.
  this->loadBaseParameter("link1");
  this->loadTipParameter("link3");

  Eigen::VectorXd pos(2);
  pos << 0.4, -0.7;

  // reference: the revolute chain
  ASSERT_TRUE(this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian_est = Eigen::Matrix<double, 6, 2>::Zero();
  ASSERT_TRUE(this->ik_->calculate_jacobian(pos, this->end_effector_, jacobian_est));
  ASSERT_GT(jacobian_est.norm(), 0.1);
  Eigen::Isometry3d end_effector_transform_est;
  ASSERT_TRUE(
    this->ik_->calculate_link_transform(pos, this->end_effector_, end_effector_transform_est));

  auto ik_continuous = std::unique_ptr<kinematics_interface::KinematicsInterface>(
    this->ik_loader_->createUnmanagedInstance(TypeParam::Name()));
  ASSERT_TRUE(ik_continuous->initialize(
    this->urdf_with_joint_type("joint1", "continuous"),
    this->node_->get_node_parameters_interface(), ""));

  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian = Eigen::Matrix<double, 6, 2>::Zero();
  ASSERT_TRUE(ik_continuous->calculate_jacobian(pos, this->end_effector_, jacobian));
  EXPECT_THAT(jacobian, MatrixNear(jacobian_est, 1e-6));

  Eigen::Isometry3d end_effector_transform;
  ASSERT_TRUE(
    ik_continuous->calculate_link_transform(pos, this->end_effector_, end_effector_transform));
  EXPECT_THAT(
    end_effector_transform.matrix(), MatrixNear(end_effector_transform_est.matrix(), 1e-6));
}

TYPED_TEST_P(TestPlugin, plugin_function_std_vector)
{
  // initialize the plugin
  ASSERT_TRUE(this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));

  // calculate end effector transform
  std::vector<double> pos = {0, 0};
  Eigen::Isometry3d end_effector_transform;
  ASSERT_TRUE(
    this->ik_->calculate_link_transform(pos, this->end_effector_, end_effector_transform));

  // convert cartesian delta to joint delta
  std::vector<double> delta_x = {0, 0, 0, 0, 0, 0};
  delta_x[2] = 1;
  std::vector<double> delta_theta = {0, 0};
  ASSERT_TRUE(this->ik_->convert_cartesian_deltas_to_joint_deltas(
    pos, delta_x, this->end_effector_, delta_theta));

  // convert joint delta to cartesian delta
  std::vector<double> delta_x_est(6);
  ASSERT_TRUE(this->ik_->convert_joint_deltas_to_cartesian_deltas(
    pos, delta_theta, this->end_effector_, delta_x_est));

  // Ensure kinematics math is correct
  EXPECT_THAT(delta_x, ::testing::Pointwise(::testing::DoubleNear(0.02), delta_x_est));

  // calculate jacobian
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian = Eigen::Matrix<double, 6, 2>::Zero();
  ASSERT_TRUE(this->ik_->calculate_jacobian(pos, this->end_effector_, jacobian));

  // calculate jacobian inverse
  Eigen::Matrix<double, Eigen::Dynamic, 6> jacobian_inverse =
    jacobian.completeOrthogonalDecomposition().pseudoInverse();
  Eigen::Matrix<double, Eigen::Dynamic, 6> jacobian_inverse_est =
    Eigen::Matrix<double, 2, 6>::Zero();
  ASSERT_TRUE(
    this->ik_->calculate_jacobian_inverse(pos, this->end_effector_, jacobian_inverse_est));

  // ensure jacobian inverse math is correct
  EXPECT_THAT(jacobian_inverse, MatrixNear(jacobian_inverse_est, 0.02));
}

TYPED_TEST_P(TestPlugin, plugin_calculate_frame_difference)
{
  // compute the difference between two cartesian frames
  Eigen::Matrix<double, 7, 1> x_a, x_b;
  x_a << 0, 1, 0, 0, 0, 0, 1;
  x_b << 2, 3, 0, 0, 1, 0, 0;
  double dt = 1.0;
  kinematics_interface::Vector6d delta_x = kinematics_interface::Vector6d::Zero();
  kinematics_interface::Vector6d delta_x_est;
  delta_x_est << 2, 2, 0, 0, 3.14, 0;
  ASSERT_TRUE(this->ik_->calculate_frame_difference(x_a, x_b, dt, delta_x));

  // ensure that difference math is correct
  EXPECT_THAT(delta_x, MatrixNear(delta_x_est, 0.02));
}

TYPED_TEST_P(TestPlugin, plugin_calculate_frame_difference_std_vector)
{
  // compute the difference between two cartesian frames
  std::vector<double> x_a(7), x_b(7);
  x_a = {0, 1, 0, 0, 0, 0, 1};
  x_b = {2, 3, 0, 0, 1, 0, 0};
  double dt = 1.0;
  std::vector<double> delta_x = {0, 0, 0, 0, 0, 0};
  std::vector<double> delta_x_est = {2, 2, 0, 0, 3.14, 0};
  ASSERT_TRUE(this->ik_->calculate_frame_difference(x_a, x_b, dt, delta_x));

  // ensure that difference math is correct
  EXPECT_THAT(delta_x, ::testing::Pointwise(::testing::DoubleNear(0.02), delta_x_est));
}

TYPED_TEST_P(TestPlugin, plugin_calculate_frame_difference_rotated_base)
{
  // Regression test: the angular part of the frame difference must be expressed in the
  // base frame for it to be useful for control.
  // Here R_a = Rz(90 deg), so a (wrong) local-frame result would point about +x while the
  // correct base-frame result points about +y.
  Eigen::Matrix<double, 7, 1> x_a, x_b;
  x_a << 0, 0, 0, 0, 0, 0.70710678, 0.70710678;  // Rz(90 deg)
  x_b << 0, 0, 0, 0.5, 0.5, 0.5, 0.5;            // Rz(90 deg) * Rx(90 deg)
  double dt = 1.0;
  kinematics_interface::Vector6d delta_x = kinematics_interface::Vector6d::Zero();
  kinematics_interface::Vector6d delta_x_est;
  delta_x_est << 0, 0, 0, 0, 1.5708, 0;  // angular velocity about +y in the base frame
  ASSERT_TRUE(this->ik_->calculate_frame_difference(x_a, x_b, dt, delta_x));

  EXPECT_THAT(delta_x, MatrixNear(delta_x_est, 1e-3));
}

TYPED_TEST_P(TestPlugin, incorrect_parameters)
{
  this->loadTipParameter("");
  EXPECT_FALSE(
    this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));

  this->loadTipParameter("unknown");
  EXPECT_FALSE(
    this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));

  this->loadBaseParameter("unknown");
  this->loadTipParameter("link2");
  EXPECT_FALSE(
    this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));

  // but this should work
  this->loadBaseParameter("link2");
  this->loadTipParameter("link1");
  EXPECT_TRUE(this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));
}

TYPED_TEST_P(TestPlugin, incorrect_input_sizes)
{
  // initialize the plugin
  ASSERT_TRUE(this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));

  // define correct values
  auto pos = Eigen::VectorXd::Zero(2);
  Eigen::Isometry3d end_effector_transform;
  kinematics_interface::Vector6d delta_x = kinematics_interface::Vector6d::Zero();
  delta_x[2] = 1;
  Eigen::VectorXd delta_theta = Eigen::VectorXd::Zero(2);
  kinematics_interface::Vector6d delta_x_est;
  Eigen::Matrix<double, Eigen::Dynamic, 6> jacobian = Eigen::Matrix<double, 2, 6>::Zero();
  Eigen::Matrix<double, 7, 1> x_a, x_b;

  // wrong size input vector
  Eigen::VectorXd vec_5 = Eigen::VectorXd::Zero(5);

  // wrong size input jacobian
  Eigen::Matrix<double, Eigen::Dynamic, 6> mat_5_6 = Eigen::Matrix<double, 5, 6>::Zero();

  // wrong value for period
  double dt = -0.1;

  // calculate transform
  ASSERT_FALSE(
    this->ik_->calculate_link_transform(vec_5, this->end_effector_, end_effector_transform));
  ASSERT_FALSE(
    this->ik_->calculate_link_transform(pos, "link_not_in_model", end_effector_transform));

  // convert cartesian delta to joint delta
  ASSERT_FALSE(this->ik_->convert_cartesian_deltas_to_joint_deltas(
    vec_5, delta_x, this->end_effector_, delta_theta));
  ASSERT_FALSE(this->ik_->convert_cartesian_deltas_to_joint_deltas(
    pos, delta_x, "link_not_in_model", delta_theta));
  ASSERT_FALSE(
    this->ik_->convert_cartesian_deltas_to_joint_deltas(pos, delta_x, this->end_effector_, vec_5));

  // convert joint delta to cartesian delta
  ASSERT_FALSE(this->ik_->convert_joint_deltas_to_cartesian_deltas(
    vec_5, delta_theta, this->end_effector_, delta_x_est));
  ASSERT_FALSE(this->ik_->convert_joint_deltas_to_cartesian_deltas(
    pos, vec_5, this->end_effector_, delta_x_est));
  ASSERT_FALSE(this->ik_->convert_joint_deltas_to_cartesian_deltas(
    pos, delta_theta, "link_not_in_model", delta_x_est));

  // calculate jacobian inverse
  ASSERT_FALSE(this->ik_->calculate_jacobian_inverse(vec_5, this->end_effector_, jacobian));
  ASSERT_FALSE(this->ik_->calculate_jacobian_inverse(pos, this->end_effector_, mat_5_6));
  ASSERT_FALSE(this->ik_->calculate_jacobian_inverse(pos, "link_not_in_model", jacobian));

  // compute the difference between two cartesian frames
  ASSERT_FALSE(this->ik_->calculate_frame_difference(x_a, x_b, dt, delta_x));
}

TYPED_TEST_P(TestPlugin, plugin_no_robot_description)
{
  this->loadURDFParameter("");
  ASSERT_FALSE(this->ik_->initialize("", this->node_->get_node_parameters_interface(), ""));
}

TYPED_TEST_P(TestPlugin, plugin_is_thread_safe)
{
  this->loadTipParameter("link3");
  ASSERT_TRUE(this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));

  // Each thread uses its own joint configuration; the plugin shares internal buffers, so without
  // a lock concurrent calls overwrite each other's state and results deviate from the serial ones.
  constexpr int kThreads = 4;
  constexpr int kIterations = 2000;
  std::vector<Eigen::VectorXd> positions;
  std::vector<Eigen::Matrix<double, 6, Eigen::Dynamic>> expected;
  for (int t = 0; t < kThreads; ++t)
  {
    positions.push_back(Eigen::VectorXd::Constant(3, 0.3 * (t + 1)));
    Eigen::Matrix<double, 6, Eigen::Dynamic> jac = Eigen::Matrix<double, 6, 3>::Zero();
    ASSERT_TRUE(this->ik_->calculate_jacobian(positions[t], this->end_effector_, jac));
    expected.push_back(jac);
  }

  std::vector<Eigen::Matrix<double, Eigen::Dynamic, 6>> expected_inverse;
  std::vector<Eigen::MatrixXd> expected_transform;
  std::vector<Eigen::VectorXd> expected_delta_theta;
  std::vector<kinematics_interface::Vector6d> expected_delta_x;
  std::vector<Eigen::Matrix<double, 7, 1>> frames_b;
  std::vector<kinematics_interface::Vector6d> expected_frame_diff;
  const kinematics_interface::Vector6d delta_x_in =
    (kinematics_interface::Vector6d() << 0.1, 0.2, 0.3, 0.01, 0.02, 0.03).finished();
  Eigen::Matrix<double, 7, 1> frame_a;
  frame_a << 0, 1, 0, 0, 0, 0, 1;
  for (int t = 0; t < kThreads; ++t)
  {
    Eigen::Matrix<double, Eigen::Dynamic, 6> jac_inv = Eigen::Matrix<double, 3, 6>::Zero();
    Eigen::Isometry3d tf;
    ASSERT_TRUE(this->ik_->calculate_jacobian_inverse(positions[t], this->end_effector_, jac_inv));
    ASSERT_TRUE(this->ik_->calculate_link_transform(positions[t], this->end_effector_, tf));
    expected_inverse.push_back(jac_inv);
    expected_transform.push_back(tf.matrix());

    Eigen::VectorXd delta_theta = Eigen::VectorXd::Zero(3);
    ASSERT_TRUE(this->ik_->convert_cartesian_deltas_to_joint_deltas(
      positions[t], delta_x_in, this->end_effector_, delta_theta));
    expected_delta_theta.push_back(delta_theta);
    kinematics_interface::Vector6d delta_x = kinematics_interface::Vector6d::Zero();
    ASSERT_TRUE(this->ik_->convert_joint_deltas_to_cartesian_deltas(
      positions[t], positions[t], this->end_effector_, delta_x));
    expected_delta_x.push_back(delta_x);

    // rotation of 0.3 * (t + 1) rad around z, so each thread computes a different difference
    const double half_angle = 0.15 * (t + 1);
    Eigen::Matrix<double, 7, 1> frame_b;
    frame_b << t + 1.0, 0, 0, 0, 0, std::sin(half_angle), std::cos(half_angle);
    Eigen::Matrix<double, 7, 1> a = frame_a;
    kinematics_interface::Vector6d frame_diff = kinematics_interface::Vector6d::Zero();
    ASSERT_TRUE(this->ik_->calculate_frame_difference(a, frame_b, 1.0, frame_diff));
    frames_b.push_back(frame_b);
    expected_frame_diff.push_back(frame_diff);
  }

  std::atomic<int> failures{0};
  std::vector<std::thread> threads;
  for (int t = 0; t < kThreads; ++t)
  {
    threads.emplace_back(
      [&, t]()
      {
        Eigen::Matrix<double, 6, Eigen::Dynamic> jac = Eigen::Matrix<double, 6, 3>::Zero();
        Eigen::Matrix<double, Eigen::Dynamic, 6> jac_inv = Eigen::Matrix<double, 3, 6>::Zero();
        Eigen::Isometry3d tf;
        Eigen::VectorXd delta_theta = Eigen::VectorXd::Zero(3);
        kinematics_interface::Vector6d delta_x, frame_diff;
        Eigen::Matrix<double, 7, 1> a = frame_a;
        Eigen::Matrix<double, 7, 1> b = frames_b[t];
        for (int i = 0; i < kIterations; ++i)
        {
          if (
            !this->ik_->calculate_jacobian(positions[t], this->end_effector_, jac) ||
            !jac.isApprox(expected[t], 1e-9) ||
            !this->ik_->calculate_jacobian_inverse(positions[t], this->end_effector_, jac_inv) ||
            !jac_inv.isApprox(expected_inverse[t], 1e-9) ||
            !this->ik_->calculate_link_transform(positions[t], this->end_effector_, tf) ||
            !tf.matrix().isApprox(expected_transform[t], 1e-9) ||
            !this->ik_->convert_cartesian_deltas_to_joint_deltas(
              positions[t], delta_x_in, this->end_effector_, delta_theta) ||
            !delta_theta.isApprox(expected_delta_theta[t], 1e-9) ||
            !this->ik_->convert_joint_deltas_to_cartesian_deltas(
              positions[t], positions[t], this->end_effector_, delta_x) ||
            !delta_x.isApprox(expected_delta_x[t], 1e-9) ||
            !this->ik_->calculate_frame_difference(a, b, 1.0, frame_diff) ||
            !frame_diff.isApprox(expected_frame_diff[t], 1e-9))
          {
            ++failures;
          }
        }
      });
  }
  for (auto & th : threads)
  {
    th.join();
  }
  EXPECT_EQ(failures.load(), 0);
}

TYPED_TEST_P(TestPlugin, plugin_jacobian_of_link_before_tip)
{
  // joint3 moves link3 but not link2, so the Jacobian of link2 has a zero joint3 column,
  // also right after the Jacobian of link3 was calculated.
  this->loadTipParameter("link3");
  ASSERT_TRUE(this->ik_->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));

  Eigen::VectorXd pos(3);
  pos << 0.3, -0.5, 0.7;

  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian_tip = Eigen::Matrix<double, 6, 3>::Zero();
  ASSERT_TRUE(this->ik_->calculate_jacobian(pos, "link3", jacobian_tip));
  ASSERT_GT(jacobian_tip.col(2).norm(), 0.5);

  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian = Eigen::Matrix<double, 6, 3>::Zero();
  ASSERT_TRUE(this->ik_->calculate_jacobian(pos, "link2", jacobian));
  EXPECT_LT(jacobian.col(2).norm(), 1e-12);

  // the other columns match a chain that ends at link2
  auto ik_link2 = std::unique_ptr<kinematics_interface::KinematicsInterface>(
    this->ik_loader_->createUnmanagedInstance(TypeParam::Name()));
  this->loadTipParameter("link2");
  ASSERT_TRUE(ik_link2->initialize(this->urdf_, this->node_->get_node_parameters_interface(), ""));
  Eigen::Matrix<double, 6, Eigen::Dynamic> jacobian_est = Eigen::Matrix<double, 6, 2>::Zero();
  ASSERT_TRUE(ik_link2->calculate_jacobian(pos.head(2), "link2", jacobian_est));
  ASSERT_GT(jacobian_est.norm(), 0.5);
  EXPECT_THAT(Eigen::MatrixXd(jacobian.leftCols(2)), MatrixNear(jacobian_est, 1e-9));

  // a joint3 delta does not move link2, also right after a link3 call
  ASSERT_TRUE(this->ik_->calculate_jacobian(pos, "link3", jacobian_tip));
  Eigen::VectorXd delta_theta = Eigen::VectorXd::Zero(3);
  delta_theta[2] = 1.0;
  kinematics_interface::Vector6d delta_x;
  ASSERT_TRUE(
    this->ik_->convert_joint_deltas_to_cartesian_deltas(pos, delta_theta, "link2", delta_x));
  EXPECT_LT(delta_x.norm(), 1e-12);
}

REGISTER_TYPED_TEST_SUITE_P(
  TestPlugin, plugin_function_basic, plugin_function_reduced_model_tip,
  plugin_function_reduced_model_base, plugin_jacobian_and_transform_in_root_frame,
  plugin_swapped_base_tip_keeps_chain_consistent, plugin_continuous_joint,
  plugin_continuous_joint_outside_chain, plugin_function_std_vector,
  plugin_calculate_frame_difference, plugin_calculate_frame_difference_std_vector,
  plugin_calculate_frame_difference_rotated_base, incorrect_parameters, incorrect_input_sizes,
  plugin_no_robot_description, plugin_is_thread_safe, plugin_jacobian_of_link_before_tip);

#endif  // KINEMATICS_INTERFACE_COMMON_TESTS_HPP_
