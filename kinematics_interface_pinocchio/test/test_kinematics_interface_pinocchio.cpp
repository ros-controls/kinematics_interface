// Copyright (c) 2025, Austrian Institute of Technology.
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
/// \author: Christoph Froehlich

#include <gmock/gmock.h>

#include "kinematics_interface_tests/kinematics_interface_common_tests.hpp"

struct PluginPinocchio
{
  static std::string Name()
  {
    return "kinematics_interface_pinocchio/KinematicsInterfacePinocchio";
  }
  static void set_custom_node_parameters(rclcpp_lifecycle::LifecycleNode::SharedPtr node)
  {
    node->declare_parameter("alpha", 0.005);
  }
};

using KinematicsInterfacePinocchioTestTypes = ::testing::Types<PluginPinocchio>;
INSTANTIATE_TYPED_TEST_SUITE_P(
  PluginTestPinocchio, TestPlugin, KinematicsInterfacePinocchioTestTypes);

using TestPluginPinocchio = TestPlugin<PluginPinocchio>;

TEST_F(TestPluginPinocchio, refuses_planar_joint_in_chain)
{
  // A planar joint takes more than one position (nq = 4, nv = 3), so it does not fit a
  // one-position-per-joint vector. Pinocchio-only: kdl_parser turns a planar joint into a
  // fixed one.
  const std::string revolute = "<joint name=\"joint2\" type=\"revolute\">";
  std::string urdf = urdf_;
  const auto at = urdf.find(revolute);
  ASSERT_NE(at, std::string::npos);
  urdf.replace(at, revolute.size(), "<joint name=\"joint2\" type=\"planar\">");
  loadBaseParameter("link1");
  loadTipParameter("link3");

  ASSERT_FALSE(ik_->initialize(urdf, node_->get_node_parameters_interface(), ""));
}
