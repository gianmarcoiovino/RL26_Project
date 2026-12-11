// pick_place_server: server dell'action /pick_place (Step 5.1b).
//
// Un goal = un trasferimento della lamiera da una stazione all'altra, da home a home:
//   PTP sopra presa -> LIN giu' -> [fra2mo: detach morsetto] -> attach link_7 -> LIN su
//   -> PTP home (passaggio: il PTP diretto pianale -> banco urta il banco) -> PTP sopra rilascio -> LIN giu' -> detach link_7 -> [fra2mo: attach morsetto] -> LIN su
//   -> PTP home
// L'orchestrator dice DOVE (stazione + posa della lamiera in world); il server sa COME
// (quota della superficie, ik_reference, yaw della flangia rispetto alla lamiera, morsetto),
// dai parametri stations.<nome>.* di pick_place.yaml.
//
// Riusa ArmMotion (ptp, lin, ikNear) senza modifiche; planning scene e attach/detach come
// pick_place_test (che resta il collaudo). In piu': box "fra2mo" nella planning scene quando
// una delle due stazioni e' il fra2mo, tolto a fine goal.
//
// Thread: l'executor gira in un thread (main), l'execute di ogni goal in un thread suo:
// MoveGroupInterface aspetta le risposte di move_group, che l'executor continua a consegnare.
// Un goal alla volta; cancel rifiutato (come il PD): il goal finisce sempre da solo.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <ctime>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <shape_msgs/msg/solid_primitive.hpp>
#include <std_msgs/msg/empty.hpp>

#include "officina_interfaces/action/pick_place.hpp"
#include "officina_manipulation/arm_motion.hpp"

using moveit::planning_interface::MoveGroupInterface;
using moveit::planning_interface::PlanningSceneInterface;
using officina_manipulation::ArmMotion;
using officina_manipulation::MotionOptions;
using officina_manipulation::MotionResult;
using PickPlace = officina_interfaces::action::PickPlace;
using GoalHandle = rclcpp_action::ServerGoalHandle<PickPlace>;
using EmptyPub = rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr;

namespace
{
struct StepFailed : std::runtime_error
{
  using std::runtime_error::runtime_error;
};

struct Station
{
  double surface_z = 0.0;              // quota della superficie superiore della lamiera
  std::vector<double> ik_reference;    // configurazione di riferimento per ikNear
  double yaw_offset = 0.0;             // yaw flangia - yaw lamiera [rad] (pianale: pi)
  std::string clamp_prefix;            // vuoto = niente morsetto
  EmptyPub clamp_attach, clamp_detach;
};

double wrap(double a) {return std::remainder(a, 2.0 * M_PI);}
}  // namespace

class PickPlaceServer
{
public:
  explicit PickPlaceServer(const rclcpp::Node::SharedPtr & node)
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
    max_pos_err_ = param<double>("max_pos_err_mm", 1.0);
    const auto sz = param<std::vector<double>>("workpiece_size", {0.30, 0.20, 0.03});
    size_ = Eigen::Vector3d(sz.at(0), sz.at(1), sz.at(2));
    const auto fb = param<std::vector<double>>("fra2mo_box", {0.34, 0.24, 0.29});
    fra2mo_box_ = Eigen::Vector3d(fb.at(0), fb.at(1), fb.at(2));

    attach_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/iiwa/workpiece/attach", 10);
    detach_pub_ = node_->create_publisher<std_msgs::msg::Empty>("/iiwa/workpiece/detach", 10);

    for (const auto & name : param<std::vector<std::string>>("station_names", {})) {
      const std::string p = "stations." + name + ".";
      Station s;
      s.surface_z = param<double>(p + "surface_z", -1.0);
      s.ik_reference = param<std::vector<double>>(p + "ik_reference", {});
      s.yaw_offset = param<double>(p + "yaw_offset", 0.0);
      s.clamp_prefix = param<std::string>(p + "clamp_prefix", "");
      if (s.surface_z < 0.0 || s.ik_reference.size() != 7) {
        throw std::runtime_error("stazione " + name + ": surface_z o ik_reference mancanti");
      }
      if (!s.clamp_prefix.empty()) {
        s.clamp_attach = node_->create_publisher<std_msgs::msg::Empty>(s.clamp_prefix + "/attach", 10);
        s.clamp_detach = node_->create_publisher<std_msgs::msg::Empty>(s.clamp_prefix + "/detach", 10);
      }
      RCLCPP_INFO(log_, "stazione %s: superficie z %.3f, yaw flangia %+.3f rad, morsetto '%s', "
        "ik_reference [%s]", name.c_str(), s.surface_z, s.yaw_offset, s.clamp_prefix.c_str(),
        str(s.ik_reference).c_str());
      stations_[name] = s;
    }
    if (stations_.empty()) {throw std::runtime_error("nessuna stazione (station_names)");}

    server_ = rclcpp_action::create_server<PickPlace>(node_, "pick_place",
        [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const PickPlace::Goal> g) {
          return onGoal(g);
        },
        [this](std::shared_ptr<GoalHandle>) {
          RCLCPP_WARN(log_, "cancel rifiutato: il goal finisce da solo");
          return rclcpp_action::CancelResponse::REJECT;
        },
        [this](std::shared_ptr<GoalHandle> gh) {
          if (worker_.joinable()) {worker_.join();}   // il goal precedente e' gia' finito (busy)
          worker_ = std::thread([this, gh]() {execute(gh);});
        });
    RCLCPP_INFO(log_, "run %s | CSV %s | server /pick_place pronto", run_id_.c_str(),
      param<std::string>("csv_path", "").c_str());
  }

  ~PickPlaceServer()
  {
    if (worker_.joinable()) {worker_.join();}
  }

private:
  template<typename T>
  T param(const std::string & name, const T & def)
  {
    T v;
    node_->get_parameter_or(name, v, def);
    return v;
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
        "~/ros2_ws/src/officina_project/logs/step5_pick_place.csv");
    o.interface = param<std::string>("command_interface", "position");
    char buf[32];
    const std::time_t now = std::time(nullptr);
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", std::localtime(&now));
    run_id_ = buf;
    o.run_id = run_id_;
    return o;
  }

  // ---------- action ----------
  rclcpp_action::GoalResponse onGoal(const std::shared_ptr<const PickPlace::Goal> & g)
  {
    const char * why = nullptr;
    if (!stations_.count(g->from_station) || !stations_.count(g->to_station)) {
      why = "stazione sconosciuta";
    } else if (g->from_station == g->to_station) {
      why = "stazione di partenza = stazione di arrivo";
    } else if (busy_.exchange(true)) {          // un goal alla volta
      why = "trasferimento gia' in corso";
    }
    if (why) {
      RCLCPP_WARN(log_, "goal rifiutato (%s -> %s): %s", g->from_station.c_str(),
        g->to_station.c_str(), why);
      return rclcpp_action::GoalResponse::REJECT;
    }
    RCLCPP_INFO(log_, "goal accettato: %s (%.3f, %.3f, %.3f) -> %s (%.3f, %.3f, %.3f)",
      g->from_station.c_str(), g->from_x, g->from_y, g->from_yaw,
      g->to_station.c_str(), g->to_x, g->to_y, g->to_yaw);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void execute(const std::shared_ptr<GoalHandle> gh)
  {
    const auto g = gh->get_goal();
    auto result = std::make_shared<PickPlace::Result>();
    const rclcpp::Time t0 = node_->now();
    max_lin_mm_ = 0.0;
    gh_ = gh;
    ++n_goal_;
    try {
      const Station & from = stations_.at(g->from_station);
      const Station & to = stations_.at(g->to_station);
      const Eigen::Vector3d s_from(g->from_x, g->from_y, from.surface_z);
      const Eigen::Vector3d s_to(g->to_x, g->to_y, to.surface_z);
      const double yf = wrap(g->from_yaw + from.yaw_offset);   // yaw della flangia
      const double yt = wrap(g->to_yaw + to.yaw_offset);
      const std::string nf = "presa " + g->from_station, nt = "rilascio " + g->to_station;

      // Planning scene: lamiera alla partenza, box del fra2mo se coinvolto.
      sceneClear();
      sceneAddWorkpiece(s_from, g->from_yaw);
      if (!from.clamp_prefix.empty()) {sceneAddFra2mo(g->from_x, g->from_y, g->from_yaw);}
      if (!to.clamp_prefix.empty()) {sceneAddFra2mo(g->to_x, g->to_y, g->to_yaw);}

      // Configurazioni sopra presa e rilascio: IK ripetibile dal riferimento della stazione.
      const auto q_from = ik(above(s_from), yf, from, nf);
      const auto q_to = ik(above(s_to), yt, to, nt);

      // Presa
      ptp(q_from, nf + ": sopra");
      lin(grasp(s_from), yf, nf + ": discesa");
      if (from.clamp_detach) {gz(from.clamp_detach, "detach morsetto");}   // mai due giunti fissi
      gz(attach_pub_, "attach link_7");
      sceneAttach();
      lin(above(s_from), yf, nf + ": salita");

      // Passaggio per home: il PTP diretto pianale -> banco porta la lamiera sotto il piano del
      // banco (fondo a ~0.74 sul bordo y 0.45, verifica offline 5.1b); da home resta sopra.
      phase("passaggio per home");
      check(motion_.ptpNamed("home", "g" + std::to_string(n_goal_) + " passaggio home"),
        "passaggio home", false);

      // Rilascio
      ptp(q_to, nt + ": sopra");
      lin(release(s_to), yt, nt + ": discesa");
      gz(detach_pub_, "detach link_7");
      sceneDetach();
      if (to.clamp_attach) {gz(to.clamp_attach, "attach morsetto");}
      lin(above(s_to), yt, nt + ": salita");
      RCLCPP_INFO(log_, "    verifica: ign model -m workpiece -p -> atteso circa (%.3f, %.3f, %.3f)",
        s_to.x(), s_to.y(), s_to.z() - size_.z() / 2.0);

      phase("ritorno home");
      check(motion_.ptpNamed("home", "g" + std::to_string(n_goal_) + " home"), "home", false);
      result->success = true;
      result->message = "OK";
    } catch (const std::exception & e) {   // StepFailed e errori di IK/parametri
      result->success = false;
      result->message = e.what();
    }
    sceneClear();   // fine goal: lamiera e fra2mo fuori dalla scena (il goal dopo li rimette)
    result->max_lin_err_mm = max_lin_mm_;
    result->duration = (node_->now() - t0).seconds();
    if (result->success) {
      RCLCPP_INFO(log_, "=== goal %d SUCCEEDED: %.1f s sim, LIN max %.3f mm ===", n_goal_,
        result->duration, result->max_lin_err_mm);
      gh->succeed(result);
    } else {
      RCLCPP_ERROR(log_, "=== goal %d ABORTED in [%s] (lamiera forse agganciata: riavviare T1-T3) ===",
        n_goal_, result->message.c_str());
      gh->abort(result);
    }
    gh_.reset();
    busy_ = false;
  }

  void phase(const std::string & text)
  {
    RCLCPP_INFO(log_, "--- %s", text.c_str());
    if (gh_) {
      auto fb = std::make_shared<PickPlace::Feedback>();
      fb->phase = text;
      gh_->publish_feedback(fb);
    }
  }

  // ---------- moti ----------
  // tool0 verso il basso con yaw: Rz(yaw) * Rx(pi) -> quaternione (cos(yaw/2), sin(yaw/2), 0, 0).
  static geometry_msgs::msg::Pose downPose(const Eigen::Vector3d & p, double yaw)
  {
    geometry_msgs::msg::Pose pose;
    pose.position.x = p.x();
    pose.position.y = p.y();
    pose.position.z = p.z();
    pose.orientation.x = std::cos(yaw / 2.0);
    pose.orientation.y = std::sin(yaw / 2.0);
    pose.orientation.z = 0.0;
    pose.orientation.w = 0.0;
    return pose;
  }

  Eigen::Vector3d grasp(const Eigen::Vector3d & s) const {return s + Eigen::Vector3d(0, 0, clearance_);}
  Eigen::Vector3d release(const Eigen::Vector3d & s) const
  {
    return grasp(s) + Eigen::Vector3d(0, 0, release_gap_);
  }
  Eigen::Vector3d above(const Eigen::Vector3d & s) const
  {
    return grasp(s) + Eigen::Vector3d(0, 0, approach_);
  }

  std::vector<double> ik(const Eigen::Vector3d & p, double yaw, const Station & st,
    const std::string & label)
  {
    std::vector<double> q;
    try {
      q = motion_.ikNear(downPose(p, yaw), flange_, st.ik_reference);
    } catch (const std::exception & e) {
      throw StepFailed("configurazione " + label + ": " + e.what());
    }
    RCLCPP_INFO(log_, "configurazione sopra (%s): [%s]", label.c_str(), str(q).c_str());
    return q;
  }

  void ptp(const std::vector<double> & q, const std::string & label)
  {
    phase(label);
    check(motion_.ptp(q, "g" + std::to_string(n_goal_) + " " + label), label, false);
  }

  void lin(const Eigen::Vector3d & p, double yaw, const std::string & label)
  {
    phase(label);
    check(motion_.lin(flange_, downPose(p, yaw), "g" + std::to_string(n_goal_) + " " + label),
      label, true);
  }

  void check(const MotionResult & r, const std::string & label, bool is_lin)
  {
    if (!r.ok) {throw StepFailed(label + ": " + r.message);}
    if (is_lin) {
      max_lin_mm_ = std::max(max_lin_mm_, r.pos_err_mm);
      RCLCPP_INFO(log_, "[%s] OK  LIN | errore finale %.3f mm, %.3f deg | esec. %.2f s sim",
        label.c_str(), r.pos_err_mm, r.rot_err_deg, r.exec_s);
      if (r.pos_err_mm > max_pos_err_) {throw StepFailed(label + ": errore LIN oltre soglia");}
    } else {
      RCLCPP_INFO(log_, "[%s] OK  PTP | errore giunti max %.3f deg | esec. %.2f s sim",
        label.c_str(), r.joint_err_deg, r.exec_s);
    }
    RCLCPP_INFO(log_, "    q fine [%s]", str(mgi_.getCurrentJointValues()).c_str());
  }

  // ---------- Gazebo (DetachableJoint) ----------
  void gz(const EmptyPub & pub, const std::string & op)
  {
    phase(op);
    const auto t0 = std::chrono::steady_clock::now();
    while (pub->get_subscription_count() == 0) {
      if (std::chrono::steady_clock::now() - t0 > std::chrono::seconds(5)) {
        throw StepFailed(op + ": nessun subscriber su " + std::string(pub->get_topic_name()));
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    pub->publish(std_msgs::msg::Empty());   // UNA volta: l'attach non va ripetuto
    motion_.sleepSim(0.5);                  // il plugin agisce al passo successivo
    RCLCPP_INFO(log_, "[%s] pubblicato su %s", op.c_str(), pub->get_topic_name());
  }

  // ---------- planning scene ----------
  static geometry_msgs::msg::Quaternion yawQ(double yaw)
  {
    geometry_msgs::msg::Quaternion q;
    q.z = std::sin(yaw / 2.0);
    q.w = std::cos(yaw / 2.0);
    return q;
  }

  moveit_msgs::msg::CollisionObject box(const std::string & id, const std::string & frame,
    const Eigen::Vector3d & dims) const
  {
    moveit_msgs::msg::CollisionObject o;
    o.id = id;
    o.header.frame_id = frame;
    shape_msgs::msg::SolidPrimitive prim;
    prim.type = shape_msgs::msg::SolidPrimitive::BOX;
    prim.dimensions = {dims.x(), dims.y(), dims.z()};
    o.primitives.push_back(prim);
    geometry_msgs::msg::Pose pose;
    pose.orientation.w = 1.0;
    o.primitive_poses.push_back(pose);
    return o;
  }

  void sceneAddWorkpiece(const Eigen::Vector3d & surface, double yaw)
  {
    auto o = box("workpiece", mgi_.getPlanningFrame(), size_);
    o.pose.position.x = surface.x();
    o.pose.position.y = surface.y();
    o.pose.position.z = surface.z() - size_.z() / 2.0;
    o.pose.orientation = yawQ(yaw);
    o.operation = moveit_msgs::msg::CollisionObject::ADD;
    if (!psi_.applyCollisionObject(o)) {throw StepFailed("lamiera nella planning scene");}
  }

  // Corpo e montanti del fra2mo: box da terra a fra2mo_box.z (1 cm sotto il pianale), centrato
  // sulla lamiera (la lamiera sta al centro del pianale, il pianale al centro di base_footprint).
  void sceneAddFra2mo(double x, double y, double yaw)
  {
    auto o = box("fra2mo", mgi_.getPlanningFrame(), fra2mo_box_);
    o.pose.position.x = x;
    o.pose.position.y = y;
    o.pose.position.z = fra2mo_box_.z() / 2.0;
    o.pose.orientation = yawQ(yaw);
    o.operation = moveit_msgs::msg::CollisionObject::ADD;
    if (!psi_.applyCollisionObject(o)) {throw StepFailed("fra2mo nella planning scene");}
  }

  // In presa: box agganciato a link_7, espresso in tool0. La flangia ha yaw = yaw lamiera + 0 o pi:
  // i lati della lamiera restano lungo gli assi di tool0, orientamento identita'.
  void sceneAttach()
  {
    moveit_msgs::msg::CollisionObject rm;
    rm.id = "workpiece";
    rm.header.frame_id = mgi_.getPlanningFrame();
    rm.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi_.applyCollisionObject(rm);

    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = attach_link_;
    aco.object = box("workpiece", flange_, size_);
    aco.object.pose.position.z = clearance_ + size_.z() / 2.0;
    aco.object.pose.orientation.w = 1.0;
    aco.object.operation = moveit_msgs::msg::CollisionObject::ADD;
    aco.touch_links = touch_links_;
    if (!psi_.applyAttachedCollisionObject(aco)) {throw StepFailed("attach MoveIt lamiera");}
  }

  // Detach: MoveIt rimette il box nel mondo alla posa corrente.
  void sceneDetach()
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = attach_link_;
    aco.object.id = "workpiece";
    aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    if (!psi_.applyAttachedCollisionObject(aco)) {throw StepFailed("detach MoveIt lamiera");}
  }

  void removeWorld(const std::string & id)
  {
    moveit_msgs::msg::CollisionObject o;
    o.id = id;
    o.header.frame_id = mgi_.getPlanningFrame();
    o.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi_.applyCollisionObject(o);
  }

  // Pulizia (errori ignorati): lamiera agganciata o nel mondo.
  void sceneClear()
  {
    moveit_msgs::msg::AttachedCollisionObject aco;
    aco.link_name = attach_link_;
    aco.object.id = "workpiece";
    aco.object.operation = moveit_msgs::msg::CollisionObject::REMOVE;
    psi_.applyAttachedCollisionObject(aco);
    removeWorld("workpiece");
    removeWorld("fra2mo");
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger log_;
  std::string run_id_;
  MoveGroupInterface mgi_;
  ArmMotion motion_;
  PlanningSceneInterface psi_;
  EmptyPub attach_pub_, detach_pub_;
  std::map<std::string, Station> stations_;
  std::string attach_link_, flange_;
  std::vector<std::string> touch_links_;
  double clearance_{0.005}, release_gap_{0.001}, approach_{0.10}, max_pos_err_{1.0};
  Eigen::Vector3d size_{0.30, 0.20, 0.03}, fra2mo_box_{0.34, 0.24, 0.29};
  rclcpp_action::Server<PickPlace>::SharedPtr server_;
  std::shared_ptr<GoalHandle> gh_;
  std::thread worker_;
  std::atomic<bool> busy_{false};
  double max_lin_mm_{0.0};
  int n_goal_{0};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions opts;
  opts.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("pick_place_server", opts);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread spinner([&exec]() {exec.spin();});   // thread 1: executor

  int rc = 0;
  try {
    PickPlaceServer server(node);    // thread 2 (per goal): execute
    spinner.join();                  // fino a Ctrl+C
  } catch (const std::exception & e) {
    RCLCPP_FATAL(node->get_logger(), "pick_place_server: %s", e.what());
    rc = 1;
  }
  rclcpp::shutdown();
  if (spinner.joinable()) {spinner.join();}
  return rc;
}
