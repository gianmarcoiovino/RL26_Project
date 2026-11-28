// Geometria di collisione dei tool per la planning scene di MoveIt (Step 4a.4).
//
// Fonte unica = model.sdf del tool (come cell_scene per la cella): si leggono le
// <collision> box/cylinder con la loro <pose>. Le parti solo visual (coppa, punta)
// restano fuori, come in Gazebo.
#pragma once

#include <string>
#include <vector>

#include <moveit_msgs/msg/attached_collision_object.hpp>
#include <moveit_msgs/msg/collision_object.hpp>

namespace officina_manipulation
{

// Primitive di collisione del modello SDF, espresse nel frame del modello.
// Lancia std::runtime_error se il file non si legge o non contiene collisioni utilizzabili.
moveit_msgs::msg::CollisionObject loadSdfCollisions(const std::string & model_sdf,
                                                    const std::string & object_id);

// Tool montato sulla flangia, come AttachedCollisionObject.
//  - agganciato a attach_link (link_7: in Gazebo tool0 è fuso in link_7);
//  - posa espressa nel frame flange_frame (tool0) = rotazione di pi attorno a x:
//    il frame del tool ha z verso l'alto in rastrelliera (corpo verso -z), tool0 ha z
//    uscente dalla flangia -> assi z opposti, origini coincidenti (faccia flangia).
//    MoveIt converte la posa in link_7 con l'URDF: l'offset 0.154 non compare qui.
moveit_msgs::msg::AttachedCollisionObject makeAttachedTool(
  const std::string & tool_name, const std::string & model_sdf,
  const std::string & attach_link, const std::string & flange_frame,
  const std::vector<std::string> & touch_links);

}  // namespace officina_manipulation
