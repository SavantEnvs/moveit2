// Fuzzes PlanningScene message ingestion: a CDR-serialized moveit_msgs/msg/PlanningScene (what
// move_group receives on /planning_scene and in ApplyPlanningScene requests) is deserialized with
// rclcpp's serializer and applied to a scene of the fixed robot with usePlanningSceneMsg (robot
// state, attached and world collision objects, object colors, ACM, octomap, fixed frames), which then
// is exported again and collision-checked.
#include <cstdint>
#include <cstring>
#include <moveit/collision_detection/collision_common.hpp>
#include <moveit/exceptions/exceptions.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>
#include <rcutils/logging.h>
#include "robot_fixture.hpp"

static moveit::core::RobotModelPtr g_model;

extern "C" int LLVMFuzzerInitialize(int*, char***)
{
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  g_model = mayhem_fixture::fixedModel();
  return g_model ? 0 : 1;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
  static rclcpp::Serialization<moveit_msgs::msg::PlanningScene> serializer;
  rclcpp::SerializedMessage serialized(size);
  auto& raw = serialized.get_rcl_serialized_message();
  if (size)
    memcpy(raw.buffer, data, size);
  raw.buffer_length = size;
  moveit_msgs::msg::PlanningScene msg;
  try
  {
    serializer.deserialize_message(&serialized, &msg);
  }
  catch (const std::exception&)
  {
    return 0;  // not a well-formed CDR PlanningScene; rejected by the middleware before MoveIt sees it
  }
  planning_scene::PlanningScene scene(g_model);  // fresh per input
  try
  {
    if (!scene.usePlanningSceneMsg(msg))
      return 0;
  }
  catch (const moveit::Exception&)
  {
    // MoveIt's declared error for unknown names (RobotModel::getVariableIndex: "throws an exception if
    // the variable is not found"), which callers are expected to handle; any other exception or
    // crash still reaches the fuzzer.
    return 0;
  }
  moveit_msgs::msg::PlanningScene out;
  scene.getPlanningSceneMsg(out);
  collision_detection::CollisionRequest req;
  collision_detection::CollisionResult res;
  scene.checkCollision(req, res);
  return 0;
}
