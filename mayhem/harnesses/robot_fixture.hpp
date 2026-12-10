// Fixed robot model shared by the harnesses and the oracle: a small two-joint arm described by an
// embedded URDF + SRDF, so no ament index / moveit_resources lookup is needed at run time.
#pragma once
#include <memory>
#include <string>
#include <moveit/robot_model/robot_model.hpp>
#include <srdfdom/model.h>
#include <urdf_parser/urdf_parser.h>

namespace mayhem_fixture
{
inline const char* kUrdf = R"(<?xml version="1.0"?>
<robot name="mini_arm">
  <link name="base_link">
    <collision><geometry><box size="0.2 0.2 0.1"/></geometry></collision>
  </link>
  <link name="link1">
    <collision><origin xyz="0 0 0.25"/><geometry><cylinder radius="0.05" length="0.5"/></geometry></collision>
  </link>
  <link name="link2">
    <collision><origin xyz="0 0 0.2"/><geometry><box size="0.05 0.05 0.4"/></geometry></collision>
  </link>
  <link name="tool"/>
  <joint name="joint1" type="revolute">
    <parent link="base_link"/><child link="link1"/><origin xyz="0 0 0.05"/><axis xyz="0 0 1"/>
    <limit lower="-3.14" upper="3.14" effort="10" velocity="1"/>
  </joint>
  <joint name="joint2" type="prismatic">
    <parent link="link1"/><child link="link2"/><origin xyz="0 0 0.5"/><axis xyz="0 0 1"/>
    <limit lower="0" upper="0.3" effort="10" velocity="1"/>
  </joint>
  <joint name="tool_joint" type="fixed">
    <parent link="link2"/><child link="tool"/><origin xyz="0 0 0.4"/>
  </joint>
</robot>)";

inline const char* kSrdf = R"(<?xml version="1.0"?>
<robot name="mini_arm">
  <group name="arm"><chain base_link="base_link" tip_link="tool"/></group>
  <group_state name="home" group="arm"><joint name="joint1" value="0"/><joint name="joint2" value="0.1"/></group_state>
  <end_effector name="ee" parent_link="tool" group="arm"/>
  <disable_collisions link1="base_link" link2="link1" reason="Adjacent"/>
  <disable_collisions link1="link1" link2="link2" reason="Adjacent"/>
</robot>)";

// Build a RobotModel from URDF + SRDF text, the way rdf_loader does; nullptr if either fails to parse.
inline moveit::core::RobotModelPtr makeModel(const std::string& urdf_text, const std::string& srdf_text)
{
  urdf::ModelInterfaceSharedPtr urdf_model = urdf::parseURDF(urdf_text);
  if (!urdf_model)
    return nullptr;
  auto srdf_model = std::make_shared<srdf::Model>();
  if (!srdf_model->initString(*urdf_model, srdf_text))
    return nullptr;
  return std::make_shared<moveit::core::RobotModel>(urdf_model, srdf_model);
}

inline moveit::core::RobotModelPtr fixedModel()
{
  return makeModel(kUrdf, kSrdf);
}
}  // namespace mayhem_fixture
