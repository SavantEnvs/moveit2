// Functional oracle for the code the fuzz targets reach, built with normal (non-sanitizer) flags from
// the same upstream sources. Prints one `PASS <name>` / `FAIL <name>` line per check; mayhem/test.sh
// counts them. Known-answer checks: parsed values, round trips, and rejection of malformed input.
#include <cmath>
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>
#include <geometric_shapes/shapes.h>
#include <moveit/distance_field/propagation_distance_field.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/robot_state/robot_state.hpp>
#include <rcutils/logging.h>
#include "robot_fixture.hpp"

static int g_failed = 0;
static void check(const std::string& name, bool ok)
{
  std::cout << (ok ? "PASS " : "FAIL ") << name << std::endl;
  if (!ok)
    ++g_failed;
}
static bool near(double a, double b)
{
  return std::fabs(a - b) < 1e-6;
}

static const char* kGoodScene = "foobar_scene\n"
                                "* foo\n"
                                "0 0 0\n"
                                "0 0 0 1\n"
                                "1\n"
                                "box\n"
                                "2.58 1.36 0.31\n"
                                "1.49257 1.00222 0.170051\n"
                                "0 0 4.16377e-05 1\n"
                                "0 0 1 0.3\n"
                                "0\n"
                                "* bar\n"
                                "0 0 0\n"
                                "0 0 0 1\n"
                                "1\n"
                                "cylinder\n"
                                "0.02 0.0001\n"
                                "0.453709 0.499136 0.355051\n"
                                "0 0 4.16377e-05 1\n"
                                "1 0 0 1\n"
                                "0\n"
                                ".\n";

int main(int argc, char** argv)
{
  rcutils_logging_set_default_logger_level(RCUTILS_LOG_SEVERITY_FATAL);
  const std::string df_path = argc > 1 ? argv[1] : "moveit_core/test_small.df";

  // --- robot model from URDF + SRDF
  auto model = mayhem_fixture::fixedModel();
  check("robot_model_parses", model != nullptr);
  if (!model)
    return 1;
  check("robot_model_name", model->getName() == "mini_arm");
  check("robot_model_variable_count", model->getVariableCount() == 2);
  check("robot_model_has_arm_group", model->hasJointModelGroup("arm"));
  check("robot_model_link_count", model->getLinkModels().size() == 4);
  {
    moveit::core::RobotState state(model);
    state.setToDefaultValues(model->getJointModelGroup("arm"), "home");
    state.update();
    const Eigen::Isometry3d& tool = state.getGlobalLinkTransform("tool");
    // base 0.05 + link1 0.5 + joint2 0.1 + tool 0.4
    check("robot_state_fk_tool_z", near(tool.translation().z(), 1.05));
  }
  check("robot_model_rejects_bad_srdf",
        mayhem_fixture::makeModel(mayhem_fixture::kUrdf, "<robot name=\"mini_arm\"><group") == nullptr);

  // --- .scene geometry text format
  {
    planning_scene::PlanningScene scene(model);
    std::istringstream in(kGoodScene);
    check("scene_load_good", scene.loadGeometryFromStream(in));
    check("scene_name", scene.getName() == "foobar_scene");
    check("scene_has_objects", scene.getWorld()->hasObject("foo") && scene.getWorld()->hasObject("bar") &&
                                   !scene.getWorld()->hasObject("baz"));
    auto foo = scene.getWorld()->getObject("foo");
    bool box_ok = foo && foo->shapes_.size() == 1 && foo->shapes_[0]->type == shapes::BOX;
    if (box_ok)
    {
      const auto* box = static_cast<const shapes::Box*>(foo->shapes_[0].get());
      box_ok = near(box->size[0], 2.58) && near(box->size[1], 1.36) && near(box->size[2], 0.31);
      box_ok = box_ok && near(foo->shape_poses_[0].translation().x(), 1.49257);
    }
    check("scene_box_dimensions_and_pose", box_ok);
    check("scene_object_color", scene.hasObjectColor("bar") && near(scene.getObjectColor("bar").r, 1.0) &&
                                    near(scene.getObjectColor("bar").a, 1.0));

    std::ostringstream out;
    scene.saveGeometryToStream(out);
    planning_scene::PlanningScene scene2(model);
    std::istringstream in2(out.str());
    bool rt = scene2.loadGeometryFromStream(in2);
    std::ostringstream out2;
    scene2.saveGeometryToStream(out2);
    check("scene_round_trip", rt && out.str() == out2.str() && scene2.getWorld()->size() == 2);
  }
  {
    planning_scene::PlanningScene scene(model);
    std::istringstream bad("malformed\n* foo\n0 0 0\n0 0 0 1\n1\nbox\n2.58 1.36\n1 1 1\n0 0 0 1\n0 0 1 0.3\n.\n");
    check("scene_rejects_malformed", !scene.loadGeometryFromStream(bad));
    std::istringstream empty("");
    check("scene_rejects_empty", !scene.loadGeometryFromStream(empty));
  }

  // --- PlanningScene message ingestion (robot state conversion + world collision objects)
  {
    planning_scene::PlanningScene scene(model);
    moveit_msgs::msg::PlanningScene msg;
    msg.is_diff = true;
    msg.robot_state.is_diff = true;
    msg.robot_state.joint_state.name = { "joint1", "joint2" };
    msg.robot_state.joint_state.position = { 0.5, 0.2 };
    moveit_msgs::msg::CollisionObject obj;
    obj.header.frame_id = "base_link";
    obj.id = "crate";
    obj.pose.orientation.w = 1.0;
    obj.pose.position.y = 2.0;
    shape_msgs::msg::SolidPrimitive prim;
    prim.type = prim.BOX;
    prim.dimensions = { 0.1, 0.2, 0.3 };
    obj.primitives.push_back(prim);
    geometry_msgs::msg::Pose ident;
    ident.orientation.w = 1.0;
    obj.primitive_poses.push_back(ident);
    obj.operation = obj.ADD;
    msg.world.collision_objects.push_back(obj);
    check("msg_apply_diff", scene.usePlanningSceneMsg(msg));
    const auto& st = scene.getCurrentState();
    check("msg_robot_state_positions",
          near(st.getVariablePosition("joint1"), 0.5) && near(st.getVariablePosition("joint2"), 0.2));
    auto crate = scene.getWorld()->getObject("crate");
    check("msg_world_object", crate && crate->shapes_.size() == 1 && near(crate->pose_.translation().y(), 2.0) &&
                                  near(static_cast<const shapes::Box*>(crate->shapes_[0].get())->size[2], 0.3));
    moveit_msgs::msg::PlanningScene out;
    scene.getPlanningSceneMsg(out);
    check("msg_export", out.world.collision_objects.size() == 1 && out.world.collision_objects[0].id == "crate" &&
                            out.robot_state.joint_state.name.size() == 2);
    moveit_msgs::msg::CollisionObject rm;
    rm.id = "crate";
    rm.operation = rm.REMOVE;
    check("msg_remove_object", scene.processCollisionObjectMsg(rm) && !scene.getWorld()->hasObject("crate"));
  }

  // --- distance field stream format
  {
    std::ifstream f(df_path, std::ios::binary);
    distance_field::PropagationDistanceField df(f, 0.25, false);
    std::ifstream f2(df_path, std::ios::binary);
    distance_field::PropagationDistanceField viaread(1.0, 1.0, 1.0, 0.5, 0.0, 0.0, 0.0, 0.25, false);
    check("df_read_from_stream", viaread.readFromStream(f2) && near(viaread.getResolution(), 0.1) &&
                                     viaread.getXNumCells() == 10);
    check("df_read_header", near(df.getResolution(), 0.1) && df.getXNumCells() == 10 && df.getYNumCells() == 10 &&
                                df.getZNumCells() == 10);
    std::ostringstream out;
    df.writeToStream(out);
    std::istringstream in(out.str());
    distance_field::PropagationDistanceField df2(in, 0.25, false);
    std::ostringstream out2;
    df2.writeToStream(out2);
    check("df_round_trip", out.str() == out2.str());

    distance_field::PropagationDistanceField built(1.0, 1.0, 1.0, 0.1, 0.0, 0.0, 0.0, 0.5, false);
    EigenSTL::vector_Vector3d pts{ Eigen::Vector3d(0.5, 0.5, 0.5) };
    built.addPointsToField(pts);
    std::ostringstream bo;
    built.writeToStream(bo);
    std::istringstream bi(bo.str());
    distance_field::PropagationDistanceField reread(bi, 0.5, false);
    check("df_obstacle_survives_round_trip",
          near(reread.getDistance(0.5, 0.5, 0.5), 0.0) && near(reread.getDistance(0.5, 0.5, 0.8), 0.3));
  }

  std::cout << "oracle: " << g_failed << " failed" << std::endl;
  return g_failed == 0 ? 0 : 1;
}
