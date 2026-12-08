// pick_place_test: collaudo dello Step 4a.5b (decisione A del 04/12).
//
// Presa DIRETTA della lamiera con la flangia (DetachableJoint link_7 -> workpiece), senza tool.
// Le due zone del banco fanno le veci del fra2mo (A, dove la lamiera parte e torna) e
// dell'area di lavoro (B):
//   home -> PTP sopra A -> LIN giu' -> attach -> LIN su -> PTP sopra B -> LIN giu' -> detach
//   -> LIN su ("si allontana di poco") -> attesa (allo Step 5b: visione) -> LIN giu' -> attach
//   -> LIN su -> PTP sopra A -> LIN giu' -> detach -> LIN su -> PTP home
//
// Movimenti: Pilz PTP verso configurazioni di giunto calcolate UNA volta all'avvio con
// ArmMotion::ikNear (4a.6.3): seme = ik_reference ruotata verso la zona, soluzione vicina al seme
// e lontana dai finecorsa, stampata nel log -> sempre lo stesso moto (dal seme 'home' l'IK
// ripartiva da semi casuali e cambiava a ogni run); Pilz LIN per gli ultimi centimetri verso pose
// ASSOLUTE in world. Dopo ogni moto si stampa la configurazione raggiunta ("q fine").
// Quote (tool0 = faccia della flangia, z verso il basso):
//   presa    = superficie + grasp_clearance          (il giunto salda con questo gioco)
//   rilascio = superficie + grasp_clearance + release_gap (lamiera 1 mm sopra il banco)
//   sopra    = superficie + grasp_clearance + approach_dz
// In MoveIt la lamiera e' un box: nel mondo quando e' appoggiata, agganciato a link_7 quando
// e' in presa (stesse dimensioni di workpiece.yaml, passate dal launch).
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <rclcpp/rclcpp.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <std_msgs/msg/empty.hpp>

#include "officina_manipulation/arm_motion.hpp"

using moveit::planning_interface::MoveGroupInterface;
using moveit::planning_interface::PlanningSceneInterface;
using officina_manipulation::ArmMotion;
using officina_manipulation::MotionOptions;
using officina_manipulation::MotionResult;

namespace
{
struct StepFailed : std::runtime_error
{
  using std::runtime_error::runtime_error;
};

struct Zone
{
  std::string name;
  Eigen::Vector3d surface;      // centro della superficie superiore della lamiera appoggiata
  std::vector<double> q_above;  // configurazione di giunto sopra la zona (calcolata all'avvio)
};
}  // namespace

class PickPlaceTest
{
public:
  explicit PickPlaceTest(const rclcpp::Node::SharedPtr & node)
  : node_(node), log_(node->get_logger()),
    mgi_(node, param<std::string>("planning_group", "iiwa_arm")),
    motion_(mgi_, node, options())
  {
    mgi_.setPoseReferenceFrame(param<std::string>("pose_frame", "world"));
    mgi_.setPlanningTime(param<double>("planning_time", 5.0));
    attach_link_ = param<std::string>("attach_link", "link_7");
    flange_ = param<std::string>("flange_frame", "tool0");
    touch_links_ = param<std::vector<std::string>>("touch_links", {"link_7", "tool0"});
    clearance_ = param<double>("grasp_clearance", 0.005);
    release_gap_ = param<double>("release_gap", 0.001);
    approach_ = param<double>("approach_dz", 0.10);
    wait_ = param<double>("wait_s", 5.0);
    max_pos_err_ = param<double>("max_pos_err_mm", 1.0);
    const auto sz = param<std::vector<double>>("workpiece_size", {0.30, 0.20, 0.03});
    size_ = Eigen::Vector3d(sz.at(0), sz.at(1), sz.at(2));
    zone_a_ = {"A", vec("zone_a_xyz", {4.0, 0.70, 0.83}), {}};
    zone_b_ = {"B", vec("zone_b_xyz", {3.60, 0.70, 0.83}), {}};
    ik_reference_ = param<std::vector<double>>("ik_reference", {});

    attach_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/iiwa/workpiece/attach", 10);
    detach_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/iiwa/workpiece/detach", 10);
    RCLCPP_INFO(log_, "run %s | transfer %s | CSV %s", run_id_.c_str(),
      param<std::string>("transfer_pipeline", "pilz").c_str(),
      param<std::string>("csv_path", "").c_str());
  }

  int run()
  {
    try {
      // Planning scene: lamiera come oggetto del mondo nella zona A.
      sceneClear();
      sceneAddWorkpiece(zone_a_.surface);

      // Configurazioni sopra le zone: IK ripetibile dal riferimento ruotato, una volta sola.
      for (Zone * z : {&zone_a_, &zone_b_}) {
        try {
          z->q_above = motion_.ikNear(downPose(above(*z)), flange_, ik_reference_);
        } catch (const std::exception & e) {
          throw StepFailed(std::string("configurazione sopra ") + z->name + ": " + e.what());
        }
        RCLCPP_INFO(log_, "configurazione sopra %s: [%s]", z->name.c_str(), str(z->q_above).c_str());
      }

      check(motion_.ptpNamed("home", "home"), "home", false);
      pick(zone_a_, true);
      place(zone_b_);
      RCLCPP_INFO(log_, "    attesa %.1f s (Step 5b: qui la visione ritrova la lamiera)", wait_);
      motion_.sleepSim(wait_);
      pick(zone_b_, false);                     // il braccio e' gia' sopra B
      place(zone_a_);
      check(motion_.ptpNamed("home", "ritorno home"), "ritorno home", false);
    } catch (const StepFailed & e) {
      RCLCPP_ERROR(log_, "=== pick_place_test: FALLITO in [%s] ===", e.what());
      return 1;
    }
    const auto & s = zone_a_.surface;
    RCLCPP_INFO(log_, "    verifica: ign model -m workpiece -p -> atteso circa (%.3f, %.3f, %.3f)",
      s.x(), s.y(), s.z() - size_.z() / 2.0);
    RCLCPP_INFO(log_, "=== pick_place_test: TUTTI I PASSI OK ===");
    return 0;
  }

private:
  template<typename T>
  T param(const std::string & name, const T & def)
  {
    T v;
    node_->get_parameter_or(name, v, def);
    return v;
  }

  Eigen::Vector3d vec(const std::string & name, const std::vector<double> & def)
  {
    const auto v = param<std::vector<double>>(name, def);
    if (v.size() != 3) {throw std::runtime_error("parametro " + name + ": servono 3 valori");}
    return Eigen::Vector3d(v[0], v[1], v[2]);
  }

  static std::string str(const std::vector<double> & q)
  {
    std::string s;
    char buf[16];
    for (size_t i = 0; i < q.size(); ++i) {
      std::snprintf(buf, sizeof(buf), "%s%.3f", i ? ", " : "", q[i]);
      s += buf;
    }
    return s;
  }

  MotionOptions options()
  {
    MotionOptions o;
    o.pilz_pipeline = param<std::string>("pilz_pipeline", "pilz");
    o.transfer_pipeline = param<std::string>("transfer_pipeline", "pilz");
    o.ptp_velocity_scaling = param<double>("ptp_velocity_scaling", 0.2);
    o.ptp_acceleration_scaling = param<double>("ptp_acceleration_scaling", 0.2);
    o.lin_velocity_scaling = param<double>("lin_velocity_scaling", 0.1);
    o.lin_acceleration_scaling = param<double>("lin_acceleration_scaling", 0.1);
    o.settle_time = param<double>("settle_time", 0.3);
    o.joint_limit_margin = param<double>("joint_limit_margin", 0.35);
    o.ik_seed_tolerance = param<double>("ik_seed_tolerance", 0.5);
    o.csv_path = param<std::string>("csv_path",
        "~/ros2_ws/src/officina_project/logs/step4a5b_pick_place.csv");
    o.interface = param<std::string>("command_interface", "position");
    char buf[32];
    const std::time_t now = std::time(nullptr);
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", std::localtime(&now));
    run_id_ = buf;
    o.run_id = run_id_;
    return o;
  }

  // tool0 rivolta verso il basso (Rx(pi)), yaw 0: assi della flangia allineati alla lamiera.
  static geometry_msgs::msg::Pose downPose(const Eigen::Vector3d & p)
  {
    geometry_msgs::msg::Pose pose;
    pose.position.x = p.x();
    pose.position.y = p.y();
    pose.position.z = p.z();
    pose.orientation.x = 1.0;   // quaternione di Rx(pi)
    pose.orientation.w = 0.0;
    return pose;
  }

  Eigen::Vector3d grasp(const Zone & z) const
  {
    return z.surface + Eigen::Vector3d(0.0, 0.0, clearance_);
  }
  Eigen::Vector3d release(const Zone & z) const
  {
    return grasp(z) + Eigen::Vector3d(0.0, 0.0, release_gap_);
  }
  Eigen::Vector3d above(const Zone & z) const
  {
    return grasp(z) + Eigen::Vector3d(0.0, 0.0, approach_);
  }

  // Esito di un moto: log + soglia sull'errore dei LIN.
  void check(const MotionResult & r, const std::string & label, bool is_lin)
  {
    if (!r.ok) {throw StepFailed(label + ": " + r.message);}
    if (is_lin) {
      RCLCPP_INFO(log_, "[%s] OK  LIN | errore finale %.3f mm, %.3f deg | pianif. %.3f s | "
        "esec. %.2f s sim%s", label.c_str(), r.pos_err_mm, r.rot_err_deg, r.plan_s, r.exec_s,
        r.attempts > 1 ? " | 2 tentativi" : "");
      if (r.pos_err_mm > max_pos_err_) {throw StepFailed(label + ": errore oltre soglia");}
    } else {
      RCLCPP_INFO(log_, "[%s] OK  PTP | errore giunti max %.3f deg | pianif. %.3f s | "
        "esec. %.2f s sim%s", label.c_str(), r.joint_err_deg, r.plan_s, r.exec_s,
        r.attempts > 1 ? " | 2 tentativi" : "");
    }
    // Configurazione raggiunta: serve a gravity_check (rho nelle pose del collaudo) e al 4a.6.4.
    RCLCPP_INFO(log_, "    q fine [%s]", str(mgi_.getCurrentJointValues()).c_str());
  }

  void lin(const Eigen::Vector3d & p, const std::string & label)
  {
    check(motion_.lin(flange_, downPose(p), label), label, true);
  }

  void pick(const Zone & z, bool transfer)
  {
    const std::string n = "presa " + z.name;
    if (transfer) {check(motion_.ptp(z.q_above, n + ": sopra"), n + ": sopra", false);}
    lin(grasp(z), n + ": discesa");
    gz(attach_pub_, "attach");
    sceneAttach();
    lin(above(z), n + ": salita");
  }

  void place(const Zone & z)
  {
    const std::string n = "rilascio " + z.name;
    check(motion_.ptp(z.q_above, n + ": sopra"), n + ": sopra", false);
    lin(release(z), n + ": discesa");
    gz(detach_pub_, "detach");
    sceneDetach();
    lin(above(z), n + ": salita");
    RCLCPP_INFO(log_, "    verifica: ign model -m workpiece -p -> atteso circa (%.3f, %.3f, %.3f)",
      z.surface.x(), z.surface.y(), z.surface.z() - size_.z() / 2.0);
  }

  // ---------- Gazebo (DetachableJoint link_7 -> workpiece) ----------
  void gz(const rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr & pub, const std::string & op)
  {
    const auto t0 = std::chrono::steady_clock::now();
    while (pub->get_subscription_count() == 0) {
      if (std::chrono::steady_clock::now() - t0 > std::chrono::seconds(5)) {
        throw StepFailed(op + " Gazebo: nessun subscriber (bridge /iiwa/workpiece non attivo?)");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    pub->publish(std_msgs::msg::Empty());   // UNA volta: l'attach non va ripetuto
    motion_.sleepSim(0.5);                  // il plugin agisce al passo di simulazione successivo
    RCLCPP_INFO(log_, "[%s Gazebo workpiece] pubblicato", op.c_str());
  }

  // ---------- planning scene ----------
  moveit_msgs::msg::CollisionObject box(const std::string & frame) const
  {
    moveit_msgs::msg::CollisionObject o;
    o.id = "workpiece";
    o.header.frame_id = frame;
    shape_msgs::msg::SolidPrimitive prim;
    prim.type = shape_msgs::msg::SolidPrimitive::BOX;
    prim.dimensions = {size_.x(), size_.y(), size_.z()};
    o.primitives.push_back(prim);
    geometry_msgs::msg::Pose pose;
    pose.orientation.w = 1.0;
    o.primitive_poses.push_back(pose);
    return o;
  }

  void sceneAddWorkpiece(const Eigen::Vector3d & surface)
  {
    auto o = box(mgi_.getPlanningFrame());
    o.pose.position.x = surface.x();
    o.pose.position.y = surface.y();
    o.pose.position.z = surface.z() - size_.z() / 2.0;
    o.pose.orientation.w = 1.0;
    o.operation = moveit_msgs::msg::CollisionObject::ADD;
    if (!psi_.applyCollisionObject(o)) {throw StepFailed("lamiera nella planning scene");}
  }

  // In presa: box agganciato a link_7, espresso in tool0 (z verso la lamiera): centro a
  // clearance + spessore/2 oltre la flangia. Prima si toglie dal mondo (stesso id).
  void sceneAttach()
  {
    moveit_msgs::msg::CollisionObject rm;
    rm.id = "workpiece";
    rm.header.frame_id = mgi_.getPlanningFrame();
    rm.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi_.applyCollisionObject(rm);

    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = attach_link_;
    aco.object = box(flange_);
    aco.object.pose.position.z = clearance_ + size_.z() / 2.0;
    aco.object.pose.orientation.w = 1.0;
    aco.object.operation = moveit_msgs::msg::CollisionObject::ADD;
    aco.touch_links = touch_links_;
    if (!psi_.applyAttachedCollisionObject(aco)) {throw StepFailed("attach MoveIt lamiera");}
    RCLCPP_INFO(log_, "[attach MoveIt workpiece su %s] OK", attach_link_.c_str());
  }

  // Detach: MoveIt rimette il box nel mondo alla posa corrente (resta ostacolo).
  void sceneDetach()
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = attach_link_;
    aco.object.id = "workpiece";
    aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    if (!psi_.applyAttachedCollisionObject(aco)) {throw StepFailed("detach MoveIt lamiera");}
    RCLCPP_INFO(log_, "[detach MoveIt workpiece] OK");
  }

  // Pulizia dei run precedenti (errori ignorati).
  void sceneClear()
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = attach_link_;
    aco.object.id = "workpiece";
    aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi_.applyAttachedCollisionObject(aco);
    moveit_msgs::msg::CollisionObject o;
    o.id = "workpiece";
    o.header.frame_id = mgi_.getPlanningFrame();
    o.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi_.applyCollisionObject(o);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger log_;
  std::string run_id_;
  MoveGroupInterface mgi_;
  ArmMotion motion_;
  PlanningSceneInterface psi_;
  rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr attach_pub_, detach_pub_;
  std::string attach_link_, flange_;
  std::vector<std::string> touch_links_;
  std::vector<double> ik_reference_;
  double clearance_{0.005}, release_gap_{0.001}, approach_{0.10}, wait_{5.0}, max_pos_err_{1.0};
  Eigen::Vector3d size_{0.30, 0.20, 0.03};
  Zone zone_a_, zone_b_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions opts;
  opts.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("pick_place_test", opts);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread spinner([&exec]() {exec.spin();});

  int rc = 1;
  {
    PickPlaceTest test(node);
    rc = test.run();
  }
  rclcpp::shutdown();
  spinner.join();
  return rc;
}
