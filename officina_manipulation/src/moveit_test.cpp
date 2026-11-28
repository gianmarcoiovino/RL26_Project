// moveit_test: nodo di prova dello Step 4a.4 (MoveGroupInterface).
//
// Sequenza (ogni passo stampa OK / FALLITO):
//   0. pulizia: stacca eventuali tool rimasti attaccati in move_group da un run precedente
//   1. home -> observe                         (pose con nome dell'SRDF, spazio dei giunti)
//   2. pre-presa slot A, end effector = tool0  (nessun tool montato) -> verifica 3 del 4a.4
//   3. attach ventosa (solo MoveIt), end effector = tcp_suction, posa sopra l'area di lavoro
//   4. detach ventosa, attach trapano, end effector = tcp_drill, stessa posa
//   5. test negativo: TCP del trapano dentro il banco -> la pianificazione DEVE fallire
//   6. detach trapano, home
// Gli attach qui sono solo nella planning scene: in Gazebo i tool restano in rastrelliera
// (l'attach fisico arriva con la discesa cartesiana, 4a.5).
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <rclcpp/rclcpp.hpp>

#include "officina_manipulation/tool_geometry.hpp"

using moveit::planning_interface::MoveGroupInterface;
using moveit::planning_interface::PlanningSceneInterface;

class MoveitTest
{
public:
  explicit MoveitTest(const rclcpp::Node::SharedPtr & node)
  : node_(node), log_(node->get_logger()),
    mgi_(node, param<std::string>("planning_group", "iiwa_arm"))
  {
    attach_link_ = param<std::string>("attach_link", "link_7");
    flange_frame_ = param<std::string>("flange_frame", "tool0");
    touch_links_ = param<std::vector<std::string>>(
      "touch_links", {"link_7", "tool0", "tcp_suction", "tcp_drill"});
    models_dir_ = ament_index_cpp::get_package_share_directory("officina_gazebo") + "/models/";

    mgi_.setPoseReferenceFrame(param<std::string>("pose_frame", "world"));
    mgi_.setPlanningTime(param<double>("planning_time", 10.0));
    mgi_.setNumPlanningAttempts(static_cast<unsigned int>(param<int64_t>("planning_attempts", 3)));
    mgi_.setMaxVelocityScalingFactor(param<double>("velocity_scaling", 0.3));
    mgi_.setMaxAccelerationScalingFactor(param<double>("acceleration_scaling", 0.3));
    RCLCPP_INFO(log_, "planning frame: %s | end effector di default: %s",
      mgi_.getPlanningFrame().c_str(), mgi_.getEndEffectorLink().c_str());
  }

  int run()
  {
    const auto pregrasp = param<std::vector<double>>("pregrasp_xyz", {4.55, -0.08, 0.781});
    const auto work = param<std::vector<double>>("work_xyz", {4.0, 0.70, 0.88});
    const double z_coll = param<double>("collision_test_z", 0.77);
    int fails = 0;
    auto step = [&](bool ok) {if (!ok) {++fails;} return ok;};

    // 0. pulizia (errori attesi se non c'era nulla di attaccato)
    detach("tool_suction", true);
    detach("tool_drill", true);

    // 1. pose con nome
    step(goNamed("home"));
    step(goNamed("observe"));

    // 2. pre-presa: tool0 sopra la flangia del tool A, z verso il basso
    step(goPose(flange_frame_, pregrasp, "pre-presa slot A (tool0)"));

    // 3. ventosa montata, pianificazione sul suo TCP
    if (step(attach("tool_suction"))) {
      step(goPose("tcp_suction", work, "area di lavoro (tcp_suction)"));
      step(detach("tool_suction"));
    }

    // 4-5. trapano montato
    if (step(attach("tool_drill"))) {
      step(goPose("tcp_drill", work, "area di lavoro (tcp_drill)"));
      std::vector<double> inside = {work[0], work[1], z_coll};
      const bool planned = planOnly("tcp_drill", inside, "test negativo (TCP dentro il banco)");
      if (planned) {
        RCLCPP_ERROR(log_, "test negativo FALLITO: pianificato un goal in collisione "
          "-> la geometria del tool non viene considerata");
        ++fails;
      } else {
        RCLCPP_INFO(log_, "test negativo OK: goal in collisione rifiutato");
      }
      step(detach("tool_drill"));
    }

    // 6. ritorno
    step(goNamed("home"));

    if (fails == 0) {
      RCLCPP_INFO(log_, "=== moveit_test: TUTTI I PASSI OK ===");
    } else {
      RCLCPP_ERROR(log_, "=== moveit_test: %d passi FALLITI ===", fails);
    }
    return fails == 0 ? 0 : 1;
  }

private:
  template<typename T>
  T param(const std::string & name, const T & def)
  {
    T v;
    node_->get_parameter_or(name, v, def);
    return v;
  }

  // Orientamento "verso il basso": z del frame lungo -z del mondo (Rx(pi)), poi yaw attorno a z mondo.
  geometry_msgs::msg::Pose downPose(const std::vector<double> & xyz)
  {
    const double yaw = param<double>("down_yaw", 0.0);
    const Eigen::Quaterniond q(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()));
    geometry_msgs::msg::Pose p;
    p.position.x = xyz.at(0);
    p.position.y = xyz.at(1);
    p.position.z = xyz.at(2);
    p.orientation.x = q.x();
    p.orientation.y = q.y();
    p.orientation.z = q.z();
    p.orientation.w = q.w();
    return p;
  }

  bool planAndExecute(const std::string & label)
  {
    MoveGroupInterface::Plan plan;
    if (!static_cast<bool>(mgi_.plan(plan))) {
      RCLCPP_ERROR(log_, "[%s] FALLITO: pianificazione", label.c_str());
      return false;
    }
    if (!static_cast<bool>(mgi_.execute(plan))) {
      RCLCPP_ERROR(log_, "[%s] FALLITO: esecuzione", label.c_str());
      return false;
    }
    RCLCPP_INFO(log_, "[%s] OK", label.c_str());
    return true;
  }

  bool goNamed(const std::string & name)
  {
    mgi_.setNamedTarget(name);
    return planAndExecute("posa " + name);
  }

  bool goPose(const std::string & eef, const std::vector<double> & xyz, const std::string & label)
  {
    mgi_.setEndEffectorLink(eef);
    const auto target = downPose(xyz);
    mgi_.setPoseTarget(target);
    const bool ok = planAndExecute(label);
    mgi_.clearPoseTargets();
    if (ok) {report(eef, target);}
    return ok;
  }

  bool planOnly(const std::string & eef, const std::vector<double> & xyz, const std::string & label)
  {
    mgi_.setEndEffectorLink(eef);
    mgi_.setPoseTarget(downPose(xyz));
    MoveGroupInterface::Plan plan;
    const bool ok = static_cast<bool>(mgi_.plan(plan));
    mgi_.clearPoseTargets();
    RCLCPP_INFO(log_, "[%s] pianificazione %s", label.c_str(), ok ? "riuscita" : "rifiutata");
    return ok;
  }

  // Posa raggiunta dell'end effector (da /joint_states + URDF) vs target.
  void report(const std::string & eef, const geometry_msgs::msg::Pose & target)
  {
    const auto cur = mgi_.getCurrentPose(eef).pose;
    const double dx = cur.position.x - target.position.x;
    const double dy = cur.position.y - target.position.y;
    const double dz = cur.position.z - target.position.z;
    const Eigen::Quaterniond qc(cur.orientation.w, cur.orientation.x, cur.orientation.y, cur.orientation.z);
    const Eigen::Quaterniond qt(target.orientation.w, target.orientation.x, target.orientation.y,
      target.orientation.z);
    RCLCPP_INFO(log_, "    %s in world: (%.4f, %.4f, %.4f) | errore posizione %.2f mm, "
      "orientamento %.3f deg", eef.c_str(), cur.position.x, cur.position.y, cur.position.z,
      1000.0 * std::sqrt(dx * dx + dy * dy + dz * dz), qc.angularDistance(qt) * 180.0 / M_PI);
  }

  bool attach(const std::string & tool)
  {
    try {
      const auto aco = officina_manipulation::makeAttachedTool(
        tool, models_dir_ + tool + "/model.sdf", attach_link_, flange_frame_, touch_links_);
      const bool ok = psi_.applyAttachedCollisionObject(aco);
      RCLCPP_INFO(log_, "[attach %s su %s: %zu primitive] %s", tool.c_str(), attach_link_.c_str(),
        aco.object.primitives.size(), ok ? "OK" : "FALLITO");
      return ok;
    } catch (const std::exception & e) {
      RCLCPP_ERROR(log_, "[attach %s] FALLITO: %s", tool.c_str(), e.what());
      return false;
    }
  }

  // Detach in MoveIt = l'oggetto torna nel mondo alla posa corrente; qui lo si rimuove anche
  // dal mondo (il tool vero è rimasto in rastrelliera). Tool in rastrelliera come ostacolo: Step 5.
  bool detach(const std::string & tool, bool quiet = false)
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = attach_link_;
    aco.object.id = tool;
    aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    const bool ok1 = psi_.applyAttachedCollisionObject(aco);
    moveit_msgs::msg::CollisionObject obj;
    obj.id = tool;
    obj.header.frame_id = mgi_.getPlanningFrame();
    obj.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    const bool ok2 = psi_.applyCollisionObject(obj);
    if (!quiet) {
      RCLCPP_INFO(log_, "[detach %s] %s", tool.c_str(), (ok1 && ok2) ? "OK" : "FALLITO");
    }
    return ok1 && ok2;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger log_;
  MoveGroupInterface mgi_;
  PlanningSceneInterface psi_;
  std::string attach_link_, flange_frame_, models_dir_;
  std::vector<std::string> touch_links_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions opts;
  // robot_description, SRDF e kinematics arrivano dal launch come parametri del nodo.
  opts.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("moveit_test", opts);

  // MoveGroupInterface ha bisogno che il nodo giri (joint_states, action, servizi).
  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread spinner([&exec]() {exec.spin();});

  int rc = 1;
  {
    MoveitTest test(node);
    rc = test.run();
  }
  rclcpp::shutdown();
  spinner.join();
  return rc;
}
