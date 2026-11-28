#include "officina_manipulation/tool_geometry.hpp"

#include <sstream>
#include <stdexcept>

#include <Eigen/Geometry>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <tinyxml2.h>

namespace officina_manipulation
{
namespace
{

// SDF <pose> = "x y z roll pitch yaw", R = Rz(yaw) Ry(pitch) Rx(roll) (assi fissi).
Eigen::Isometry3d parsePose(const tinyxml2::XMLElement * parent)
{
  double v[6] = {0, 0, 0, 0, 0, 0};
  const tinyxml2::XMLElement * el = parent ? parent->FirstChildElement("pose") : nullptr;
  if (el && el->GetText()) {
    std::istringstream ss(el->GetText());
    for (double & x : v) {
      if (!(ss >> x)) {break;}
    }
  }
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() << v[0], v[1], v[2];
  T.linear() = (Eigen::AngleAxisd(v[5], Eigen::Vector3d::UnitZ()) *
                Eigen::AngleAxisd(v[4], Eigen::Vector3d::UnitY()) *
                Eigen::AngleAxisd(v[3], Eigen::Vector3d::UnitX())).toRotationMatrix();
  return T;
}

geometry_msgs::msg::Pose toPose(const Eigen::Isometry3d & T)
{
  geometry_msgs::msg::Pose p;
  p.position.x = T.translation().x();
  p.position.y = T.translation().y();
  p.position.z = T.translation().z();
  const Eigen::Quaterniond q(T.rotation());
  p.orientation.x = q.x();
  p.orientation.y = q.y();
  p.orientation.z = q.z();
  p.orientation.w = q.w();
  return p;
}

double childDouble(const tinyxml2::XMLElement * el, const char * name)
{
  const tinyxml2::XMLElement * c = el->FirstChildElement(name);
  if (!c || !c->GetText()) {
    throw std::runtime_error(std::string("manca <") + name + ">");
  }
  return std::stod(c->GetText());
}

}  // namespace

moveit_msgs::msg::CollisionObject loadSdfCollisions(const std::string & model_sdf,
                                                    const std::string & object_id)
{
  tinyxml2::XMLDocument doc;
  if (doc.LoadFile(model_sdf.c_str()) != tinyxml2::XML_SUCCESS) {
    throw std::runtime_error("impossibile leggere " + model_sdf);
  }
  const tinyxml2::XMLElement * sdf = doc.FirstChildElement("sdf");
  const tinyxml2::XMLElement * model = sdf ? sdf->FirstChildElement("model") : nullptr;
  if (!model) {
    throw std::runtime_error("nessun <model> in " + model_sdf);
  }

  moveit_msgs::msg::CollisionObject obj;
  obj.id = object_id;
  obj.pose.orientation.w = 1.0;

  for (auto * link = model->FirstChildElement("link"); link; link = link->NextSiblingElement("link")) {
    const Eigen::Isometry3d T_link = parsePose(link);
    for (auto * col = link->FirstChildElement("collision"); col;
      col = col->NextSiblingElement("collision"))
    {
      const tinyxml2::XMLElement * geom = col->FirstChildElement("geometry");
      if (!geom) {continue;}
      shape_msgs::msg::SolidPrimitive prim;
      if (const auto * box = geom->FirstChildElement("box")) {
        prim.type = shape_msgs::msg::SolidPrimitive::BOX;
        std::istringstream ss(box->FirstChildElement("size")->GetText());
        prim.dimensions.resize(3);
        ss >> prim.dimensions[0] >> prim.dimensions[1] >> prim.dimensions[2];
      } else if (const auto * cyl = geom->FirstChildElement("cylinder")) {
        prim.type = shape_msgs::msg::SolidPrimitive::CYLINDER;
        prim.dimensions.resize(2);
        prim.dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_HEIGHT] = childDouble(cyl, "length");
        prim.dimensions[shape_msgs::msg::SolidPrimitive::CYLINDER_RADIUS] = childDouble(cyl, "radius");
      } else {
        continue;  // mesh/sfere: non usate nei tool a primitive
      }
      obj.primitives.push_back(prim);
      obj.primitive_poses.push_back(toPose(T_link * parsePose(col)));
    }
  }
  if (obj.primitives.empty()) {
    throw std::runtime_error("nessuna collisione box/cylinder in " + model_sdf);
  }
  return obj;
}

moveit_msgs::msg::AttachedCollisionObject makeAttachedTool(
  const std::string & tool_name, const std::string & model_sdf,
  const std::string & attach_link, const std::string & flange_frame,
  const std::vector<std::string> & touch_links)
{
  moveit_msgs::msg::AttachedCollisionObject aco;
  aco.link_name = attach_link;
  aco.object = loadSdfCollisions(model_sdf, tool_name);
  aco.object.header.frame_id = flange_frame;
  // Rx(pi): quaternione (x=1, y=0, z=0, w=0). Origine tool = origine tool0.
  aco.object.pose.orientation.x = 1.0;
  aco.object.pose.orientation.w = 0.0;
  aco.object.operation = moveit_msgs::msg::CollisionObject::ADD;
  aco.touch_links = touch_links;
  return aco;
}

}  // namespace officina_manipulation
