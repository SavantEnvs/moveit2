// Fuzzes PlanningScene::loadGeometryFromStream: the `.scene` text format MoveIt loads from files
// (load_geometry_from_file, publish_scene_from_text, warehouse import). Parsed geometry is then
// saved again and checked for collisions against the fixed robot.
#include <cstdint>
#include <sstream>
#include <string>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/collision_detection/collision_common.hpp>
#include <rcutils/logging.h>
#include "robot_fixture.hpp"

static moveit::core::RobotModelPtr g_model;

extern "C" int LLVMFuzzerInitialize(int*, char***)
{
  // Parse errors are logged on every rejected input; keep the fuzzer output readable.
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  g_model = mayhem_fixture::fixedModel();
  return g_model ? 0 : 1;
}

extern "C" int LLVMFuzzerTestOneInput(const uint8_t* data, size_t size)
{
  // A fresh scene per input: nothing parsed from one input survives into the next.
  planning_scene::PlanningScene scene(g_model);
  std::istringstream in(std::string(reinterpret_cast<const char*>(data), size));
  if (!scene.loadGeometryFromStream(in))
    return 0;
  std::ostringstream out;
  scene.saveGeometryToStream(out);
  collision_detection::CollisionRequest req;
  collision_detection::CollisionResult res;
  scene.checkCollision(req, res);
  return 0;
}
