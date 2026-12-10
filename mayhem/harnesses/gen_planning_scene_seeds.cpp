// Writes the fuzz_planning_scene_msg seeds (CDR-serialized PlanningScene messages) into the directory
// given as argv[1]. Not part of the build; kept so the committed seeds can be regenerated.
#include <fstream>
#include <string>
#include <moveit_msgs/msg/planning_scene.hpp>
#include <rclcpp/serialization.hpp>
#include <rclcpp/serialized_message.hpp>

static void write(const std::string& path, const moveit_msgs::msg::PlanningScene& msg)
{
  rclcpp::Serialization<moveit_msgs::msg::PlanningScene> s;
  rclcpp::SerializedMessage out;
  s.serialize_message(&msg, &out);
  auto& raw = out.get_rcl_serialized_message();
  std::ofstream(path, std::ios::binary).write(reinterpret_cast<const char*>(raw.buffer), raw.buffer_length);
}

int main(int argc, char** argv)
{
  const std::string dir = argc > 1 ? argv[1] : ".";
  moveit_msgs::msg::PlanningScene msg;
  msg.name = "seed";
  msg.robot_model_name = "mini_arm";
  msg.is_diff = false;
  msg.robot_state.joint_state.name = { "joint1", "joint2" };
  msg.robot_state.joint_state.position = { 0.3, 0.1 };
  moveit_msgs::msg::CollisionObject box;
  box.header.frame_id = "base_link";
  box.id = "box";
  box.pose.orientation.w = 1.0;
  shape_msgs::msg::SolidPrimitive prim;
  prim.type = prim.BOX;
  prim.dimensions = { 0.2, 0.3, 0.4 };
  box.primitives.push_back(prim);
  geometry_msgs::msg::Pose p;
  p.orientation.w = 1.0;
  p.position.x = 0.5;
  box.primitive_poses.push_back(p);
  box.subframe_names = { "corner" };
  box.subframe_poses = { p };
  box.operation = box.ADD;
  msg.world.collision_objects.push_back(box);
  moveit_msgs::msg::ObjectColor color;
  color.id = "box";
  color.color.r = 1.0;
  color.color.a = 1.0;
  msg.object_colors.push_back(color);
  write(dir + "/world_box.cdr", msg);

  moveit_msgs::msg::PlanningScene diff;
  diff.is_diff = true;
  moveit_msgs::msg::AttachedCollisionObject att;
  att.link_name = "tool";
  att.object.id = "held";
  att.object.header.frame_id = "tool";
  att.object.pose.orientation.w = 1.0;
  shape_msgs::msg::SolidPrimitive cyl;
  cyl.type = cyl.CYLINDER;
  cyl.dimensions = { 0.1, 0.02 };
  att.object.primitives.push_back(cyl);
  att.object.primitive_poses.push_back(p);
  shape_msgs::msg::Mesh mesh;
  mesh.vertices.resize(3);
  mesh.vertices[1].x = 0.1;
  mesh.vertices[2].y = 0.1;
  shape_msgs::msg::MeshTriangle tri;
  tri.vertex_indices = { 0, 1, 2 };
  mesh.triangles.push_back(tri);
  att.object.meshes.push_back(mesh);
  att.object.mesh_poses.push_back(p);
  att.object.operation = att.object.ADD;
  att.touch_links = { "link2" };
  diff.robot_state.attached_collision_objects.push_back(att);
  diff.robot_state.is_diff = true;
  diff.allowed_collision_matrix.entry_names = { "link1", "link2" };
  diff.allowed_collision_matrix.entry_values.resize(2);
  diff.allowed_collision_matrix.entry_values[0].enabled = { false, true };
  diff.allowed_collision_matrix.entry_values[1].enabled = { true, false };
  geometry_msgs::msg::TransformStamped tf;
  tf.header.frame_id = "base_link";
  tf.child_frame_id = "camera";
  tf.transform.rotation.w = 1.0;
  diff.fixed_frame_transforms.push_back(tf);
  write(dir + "/diff_attached.cdr", diff);
  return 0;
}
