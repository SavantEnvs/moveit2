// Fuzzes RobotModel construction from a robot description: URDF and SRDF XML (what a MoveIt node
// reads from robot_description / robot_description_semantic). Input = URDF, the separator line
// below, then SRDF. The model is then used: default state, forward kinematics, group lookups.
#include <cstdint>
#include <sstream>
#include <string>
#include <moveit/robot_state/robot_state.hpp>
#include <rcutils/logging.h>
#include "robot_fixture.hpp"

static const std::string kSeparator = "\n<!--SRDF-->\n";

extern "C" int LLVMFuzzerInitialize(int*, char***)
{
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  return 0;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
  const std::string input(reinterpret_cast<const char*>(data), size);
  const size_t sep = input.find(kSeparator);
  if (sep == std::string::npos)
    return -1;  // not a URDF+SRDF pair
  auto model = mayhem_fixture::makeModel(input.substr(0, sep), input.substr(sep + kSeparator.size()));
  if (!model)
    return 0;
  std::ostringstream info;
  model->printModelInfo(info);
  moveit::core::RobotState state(model);
  state.setToDefaultValues();
  state.update();
  for (const moveit::core::JointModelGroup* group : model->getJointModelGroups())
  {
    for (const std::string& name : group->getDefaultStateNames())
      state.setToDefaultValues(group, name);
    state.update();
  }
  return 0;
}
