// tool_change_test: collaudo dello Step 4a.5.
//
// Presa e rilascio dei tool in rastrelliera con tratti CARTESIANI (computeCartesianPath,
// fraction == 1.0) e attach/detach FISICO in Gazebo (DetachableJoint) insieme all'attach
// nella planning scene (tool_geometry, 4a.4). Prova di discesa/risalita sul banco col trapano.
//
// Pose ASSOLUTE in world, tutte con z del frame verso il basso (downPose), calcolate una volta
// dal punto di presa g = origine reale del tool (ign model) + grasp_clearance, per tool0:
//   P0 = g + (0,0,approach)  pre-presa     P1 = g                   presa
//   P2 = g + (0,0,lift)      sollevato     P3 = P2 + extract        fuori dalla tasca
//   P4 = P3 + (0,0,approach) uscita        R1 = g + (0,0,release_gap) rilascio
// Presa:    OMPL -> P0 -> retta P1 -> attach Gazebo + MoveIt -> rette P2, P3, P4 -> ritirata
// Rilascio: OMPL -> P4 -> rette P3, P2, R1 -> detach Gazebo + MoveIt -> retta P0 -> ritirata
// Ritirata = retta fino a (x + retreat_dx, y, safe_z): i movimenti liberi partono alti e fuori
// dalla verticale degli slot (il tool rimasto in rastrelliera non e' nella planning scene).
// Il DetachableJoint salda alla posa CORRENTE: il gioco resta tra flangia e tool, quindi lo
// stesso offset va in MoveIt e il TCP reale sta 'clearance' oltre i frame tcp_*.
//
// Sequenza: home -> presa ventosa -> rilascio ventosa -> presa trapano -> banco (giu' 5 cm,
// 2 s, su) -> rilascio trapano -> home. Si ferma al primo passo fallito (il braccio resta
// dov'e': niente movimenti con un tool a meta' tasca).
// Ogni tratto cartesiano: riga di log + riga nel CSV (scostamento dalla retta, errore finale
// rispetto al punto nominale, orientamento rispetto alla verticale).
#include <chrono>
#include <cmath>
#include <ctime>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Geometry>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <moveit/move_group_interface/move_group_interface.h>
#include <moveit/planning_scene_interface/planning_scene_interface.h>
#include <moveit/robot_state/robot_state.h>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/empty.hpp>

#include "officina_manipulation/cartesian_move.hpp"
#include "officina_manipulation/tool_geometry.hpp"

using moveit::planning_interface::MoveGroupInterface;
using moveit::planning_interface::PlanningSceneInterface;
using officina_manipulation::LineMoveOptions;

namespace
{
struct StepFailed : std::runtime_error
{
  using std::runtime_error::runtime_error;
};
}  // namespace

class ToolChangeTest
{
public:
  explicit ToolChangeTest(const rclcpp::Node::SharedPtr & node)
  : node_(node), log_(node->get_logger()),
    mgi_(node, param<std::string>("planning_group", "iiwa_arm"))
  {
    attach_link_ = param<std::string>("attach_link", "link_7");
    flange_frame_ = param<std::string>("flange_frame", "tool0");
    touch_links_ = param<std::vector<std::string>>(
      "touch_links", {"link_7", "tool0", "tcp_suction", "tcp_drill"});
    models_dir_ = ament_index_cpp::get_package_share_directory("officina_gazebo") + "/models/";

    clearance_ = param<double>("grasp_clearance", 0.005);
    approach_ = param<double>("approach_dz", 0.05);
    lift_ = param<double>("lift_dz", 0.005);
    release_gap_ = param<double>("release_gap", 0.001);  // colletto sopra i bordi al detach
    joint_margin_ = param<double>("joint_limit_margin", 0.35);  // [rad] distanza minima dai finecorsa
    ik_attempts_ = static_cast<int>(param<int64_t>("ik_attempts", 20));
    safe_z_ = param<double>("safe_z", 0.95);             // quota di sicurezza sopra la rastrelliera
    retreat_dx_ = param<double>("retreat_dx", -0.15);    // allontanamento dalla rastrelliera (-x)
    const auto ex = param<std::vector<double>>("extract_delta", {-0.08, 0.0, 0.0});
    extract_ = Eigen::Vector3d(ex.at(0), ex.at(1), ex.at(2));
    settle_ = param<double>("attach_settle", 0.5);
    check_pause_ = param<double>("check_pause", 5.0);
    max_dev_thr_ = param<double>("max_dev_mm_threshold", 1.0);
    end_err_thr_ = param<double>("end_err_mm_threshold", 0.5);
    check_thr_ = param<bool>("check_thresholds", true);
    csv_path_ = param<std::string>("csv_path",
        "~/ros2_ws/src/officina_project/logs/step4a5_cartesian.csv");
    interface_ = param<std::string>("command_interface", "position");

    line_.eef_step = param<double>("eef_step", 0.005);
    line_.jump_threshold = param<double>("jump_threshold", 0.0);
    line_.avoid_collisions = param<bool>("cartesian_avoid_collisions", true);
    line_.velocity_scaling = param<double>("cartesian_velocity_scaling", 0.05);
    line_.acceleration_scaling = param<double>("cartesian_acceleration_scaling", 0.05);

    mgi_.setPoseReferenceFrame(param<std::string>("pose_frame", "world"));
    mgi_.setPlanningTime(param<double>("planning_time", 10.0));
    mgi_.setNumPlanningAttempts(static_cast<unsigned int>(param<int64_t>("planning_attempts", 3)));
    mgi_.setMaxVelocityScalingFactor(param<double>("velocity_scaling", 1.0));
    mgi_.setMaxAccelerationScalingFactor(param<double>("acceleration_scaling", 1.0));

    // Publisher dei DetachableJoint (bridge officina_attach_bridge, ROS -> Gazebo).
    for (const std::string tool : {"tool_suction", "tool_drill"}) {
      for (const std::string op : {"attach", "detach"}) {
        const std::string topic = "/iiwa/" + tool + "/" + op;
        pubs_[topic] = node_->create_publisher<std_msgs::msg::Empty>(topic, 10);
      }
    }
    char buf[32];
    const std::time_t now = std::time(nullptr);
    std::strftime(buf, sizeof(buf), "%Y%m%d_%H%M%S", std::localtime(&now));
    run_id_ = buf;
    RCLCPP_INFO(log_, "planning frame %s | run %s | CSV %s", mgi_.getPlanningFrame().c_str(),
      run_id_.c_str(), csv_path_.c_str());
  }

  int run()
  {
    // Pulizia solo in MoveIt (un detach fisico qui farebbe cadere un tool rimasto in mano:
    // in quel caso si riavvia la scena).
    sceneDetach("tool_suction", true);
    sceneDetach("tool_drill", true);
    try {
      goNamed("home");
      pick("tool_suction");
      place("tool_suction");
      pick("tool_drill");
      benchTest();
      place("tool_drill");
      goNamed("home");
    } catch (const StepFailed & e) {
      RCLCPP_ERROR(log_, "=== tool_change_test: FALLITO in [%s] ===", e.what());
      return 1;
    }
    RCLCPP_INFO(log_, "=== tool_change_test: TUTTI I PASSI OK === (CSV: %s)", csv_path_.c_str());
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

  // Origine reale del tool in rastrelliera (misurata con ign model), dallo yaml.
  Eigen::Vector3d slot(const std::string & tool)
  {
    const auto v = param<std::vector<double>>(tool + ".slot_xyz", {});
    if (v.size() != 3) {throw StepFailed("parametro " + tool + ".slot_xyz mancante");}
    return Eigen::Vector3d(v[0], v[1], v[2]);
  }

  void sleepSim(double sec)
  {
    const rclcpp::Time t0 = node_->now();
    while (rclcpp::ok() && (node_->now() - t0).seconds() < sec) {
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
  }

  // ---------- movimenti ----------
  geometry_msgs::msg::Pose downPose(const Eigen::Vector3d & p)
  {
    const double yaw = param<double>("down_yaw", 0.0);
    const Eigen::Quaterniond q(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(M_PI, Eigen::Vector3d::UnitX()));
    geometry_msgs::msg::Pose pose;
    pose.position.x = p.x();
    pose.position.y = p.y();
    pose.position.z = p.z();
    pose.orientation.x = q.x();
    pose.orientation.y = q.y();
    pose.orientation.z = q.z();
    pose.orientation.w = q.w();
    return pose;
  }

  void planExec(const std::string & label)
  {
    MoveGroupInterface::Plan plan;
    if (!static_cast<bool>(mgi_.plan(plan))) {throw StepFailed(label + ": pianificazione");}
    if (!static_cast<bool>(mgi_.execute(plan))) {throw StepFailed(label + ": esecuzione");}
    RCLCPP_INFO(log_, "[%s] OK", label.c_str());
  }

  void goNamed(const std::string & name)
  {
    mgi_.setNamedTarget(name);
    planExec("posa " + name);
  }

  // Movimento libero (OMPL) dell'end effector eef su p, z verso il basso.
  // Il target nei giunti si sceglie qui, con un'IK che:
  //  - parte dalla configurazione attuale (soluzione vicina, niente rotazioni del gomito);
  //  - SCARTA le soluzioni con un giunto a meno di joint_limit_margin dal finecorsa: i tratti
  //    cartesiani che seguono partono da questa configurazione e, se un giunto e' gia' al
  //    limite, in Gazebo si blocca e il TCP esce dalla retta (04/12: a2 e a6 a -2.094);
  //  - se la prima prova fallisce, riprova da semi casuali.
  void goFree(const std::string & eef, const Eigen::Vector3d & p, const std::string & label)
  {
    auto cur = mgi_.getCurrentState(1.0);
    if (!cur) {throw StepFailed(label + ": stato corrente non disponibile");}
    moveit::core::RobotState target(*cur);
    const auto * jmg = target.getJointModelGroup(mgi_.getName());
    const double margin = joint_margin_;
    auto far_from_limits = [margin](moveit::core::RobotState *,
        const moveit::core::JointModelGroup * g, const double * q) {
        const auto & joints = g->getActiveJointModels();
        for (size_t i = 0; i < joints.size(); ++i) {
          const auto & b = joints[i]->getVariableBounds()[0];
          if (b.position_bounded_ &&
            (q[i] < b.min_position_ + margin || q[i] > b.max_position_ - margin))
          {
            return false;
          }
        }
        return true;
      };
    const auto pose = downPose(p);
    bool found = target.setFromIK(jmg, pose, eef, 0.1, far_from_limits);
    for (int k = 0; !found && k < ik_attempts_; ++k) {
      target.setToRandomPositions(jmg);
      found = target.setFromIK(jmg, pose, eef, 0.1, far_from_limits);
    }
    if (!found) {
      throw StepFailed(label + ": IK senza soluzione lontana dai finecorsa");
    }
    mgi_.setStartStateToCurrentState();
    mgi_.setJointValueTarget(target);
    planExec(label + " (OMPL, " + eef + ")");
  }

  // Tratto cartesiano in linea retta fino al punto ASSOLUTO p (z verso il basso): log + CSV + soglie.
  void line(const std::string & eef, const Eigen::Vector3d & p, const std::string & label)
  {
    const auto r = officina_manipulation::linearMoveTo(mgi_, node_, eef, downPose(p), line_);
    officina_manipulation::appendCsv(csv_path_, run_id_, interface_, label, eef, r);
    if (!r.ok) {
      RCLCPP_ERROR(log_, "[%s] %s (fraction %.3f)", label.c_str(), r.message.c_str(), r.fraction);
      throw StepFailed(label);
    }
    RCLCPP_INFO(log_, "[%s] OK  %s %.1f mm | fraction %.3f | %zu punti | scostamento max %.3f mm "
      "rms %.3f mm | errore finale %.3f mm | rot max %.3f deg | %.2f s sim", label.c_str(),
      eef.c_str(), r.length_mm, r.fraction, r.n_waypoints, r.max_dev_mm, r.rms_dev_mm,
      r.end_err_mm, r.max_rot_deg, r.duration_s);
    if (check_thr_ && (r.max_dev_mm > max_dev_thr_ || r.end_err_mm > end_err_thr_)) {
      throw StepFailed(label + ": errore oltre soglia");
    }
  }

  // ---------- attach / detach ----------
  void gz(const std::string & tool, const std::string & op)
  {
    const auto & pub = pubs_.at("/iiwa/" + tool + "/" + op);
    const auto t0 = std::chrono::steady_clock::now();
    while (pub->get_subscription_count() == 0) {
      if (std::chrono::steady_clock::now() - t0 > std::chrono::seconds(5)) {
        throw StepFailed(op + " Gazebo " + tool + ": nessun subscriber (bridge non attivo?)");
      }
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    pub->publish(std_msgs::msg::Empty());  // UNA volta: l'attach non va ripetuto
    sleepSim(settle_);                     // il plugin crea/toglie il giunto al passo successivo
    RCLCPP_INFO(log_, "[%s Gazebo %s] pubblicato", op.c_str(), tool.c_str());
  }

  void sceneAttach(const std::string & tool)
  {
    try {
      auto aco = officina_manipulation::makeAttachedTool(
        tool, models_dir_ + tool + "/model.sdf", attach_link_, flange_frame_, touch_links_);
      // Gioco di presa: il tool e' saldato 'clearance' oltre la flangia, lungo +z di tool0.
      aco.object.pose.position.z = clearance_;
      if (!psi_.applyAttachedCollisionObject(aco)) {throw StepFailed("attach MoveIt " + tool);}
      RCLCPP_INFO(log_, "[attach MoveIt %s: %zu primitive, offset %.1f mm] OK", tool.c_str(),
        aco.object.primitives.size(), 1000.0 * clearance_);
    } catch (const StepFailed &) {
      throw;
    } catch (const std::exception & e) {
      throw StepFailed(std::string("attach MoveIt ") + tool + ": " + e.what());
    }
  }

  // Detach in MoveIt: l'oggetto torna nel mondo, poi lo si toglie anche da li'
  // (tool in rastrelliera come ostacolo: Step 5, AttachManager).
  bool sceneDetach(const std::string & tool, bool quiet = false)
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
      if (!(ok1 && ok2)) {throw StepFailed("detach MoveIt " + tool);}
      RCLCPP_INFO(log_, "[detach MoveIt %s] OK", tool.c_str());
    }
    return ok1 && ok2;
  }

  // Posa attesa del tool in Gazebo = tool0 nominale - clearance lungo z (tool0 punta in basso).
  void expectGazebo(const std::string & tool, const Eigen::Vector3d & tool0)
  {
    RCLCPP_INFO(log_, "    verifica: ign model -m %s -p  -> atteso (%.3f, %.3f, %.3f); "
      "pausa %.1f s sim", tool.c_str(), tool0.x(), tool0.y(), tool0.z() - clearance_, check_pause_);
    sleepSim(check_pause_);
  }

  // ---------- sequenze ----------
  // Punti assoluti di tool0 per la presa/il rilascio del tool (vedi intestazione).
  struct RackPoints
  {
    Eigen::Vector3d P0, P1, P2, P3, P4, R1;
  };

  // Ritirata dalla rastrelliera in linea retta: verso -x (lato del robot) e in alto fino a
  // safe_z. Il tool rimasto in rastrelliera non e' nella planning scene: il movimento libero
  // successivo (OMPL) parte da qui, alto e fuori dalla verticale degli slot, invece che
  // 5 cm sopra di essi.
  void retreat(const Eigen::Vector3d & from, const std::string & label)
  {
    const Eigen::Vector3d safe(from.x() + retreat_dx_, from.y(), safe_z_);
    line(flange_frame_, safe, label + ": ritirata");
  }

  RackPoints rackPoints(const std::string & tool)
  {
    RackPoints k;
    k.P1 = slot(tool) + Eigen::Vector3d(0.0, 0.0, clearance_);
    k.P0 = k.P1 + Eigen::Vector3d(0.0, 0.0, approach_);
    k.P2 = k.P1 + Eigen::Vector3d(0.0, 0.0, lift_);
    k.P3 = k.P2 + extract_;
    k.P4 = k.P3 + Eigen::Vector3d(0.0, 0.0, approach_);
    k.R1 = k.P1 + Eigen::Vector3d(0.0, 0.0, release_gap_);
    return k;
  }

  void pick(const std::string & tool)
  {
    const auto k = rackPoints(tool);
    const std::string f = flange_frame_;
    RCLCPP_INFO(log_, "--- presa %s: tool0 in presa a (%.3f, %.3f, %.4f) ---", tool.c_str(),
      k.P1.x(), k.P1.y(), k.P1.z());
    goFree(f, k.P0, "pre-presa " + tool);
    line(f, k.P1, "presa " + tool + ": discesa");
    gz(tool, "attach");
    sceneAttach(tool);
    line(f, k.P2, "presa " + tool + ": sollevamento");
    line(f, k.P3, "presa " + tool + ": estrazione");
    line(f, k.P4, "presa " + tool + ": uscita");
    expectGazebo(tool, k.P4);
    retreat(k.P4, "presa " + tool);
  }

  void place(const std::string & tool)
  {
    const auto k = rackPoints(tool);
    const std::string f = flange_frame_;
    RCLCPP_INFO(log_, "--- rilascio %s ---", tool.c_str());
    goFree(f, k.P4, "uscita " + tool);
    line(f, k.P3, "rilascio " + tool + ": discesa");
    line(f, k.P2, "rilascio " + tool + ": inserimento");
    line(f, k.R1, "rilascio " + tool + ": appoggio");
    gz(tool, "detach");
    sceneDetach(tool);
    line(f, k.P0, "rilascio " + tool + ": risalita");
    retreat(k.P0, "rilascio " + tool);
    const Eigen::Vector3d s = slot(tool);
    RCLCPP_INFO(log_, "    verifica: ign model -m %s -p  -> atteso circa (%.3f, %.3f, %.3f)",
      tool.c_str(), s.x(), s.y(), s.z());
  }

  // Prova trapano: la PUNTA reale va a bench_tcp_xyz, poi scende di bench_dz. Il frame
  // tcp_drill (URDF) sta 'clearance' sopra la punta reale -> lo si comanda a z + clearance.
  void benchTest()
  {
    const auto v = param<std::vector<double>>("bench_tcp_xyz", {4.0, 0.70, 0.88});
    const double dz = param<double>("bench_dz", 0.05);
    const double dwell = param<double>("drill_dwell", 2.0);
    const Eigen::Vector3d above(v.at(0), v.at(1), v.at(2) + clearance_);
    const Eigen::Vector3d down = above - Eigen::Vector3d(0.0, 0.0, dz);
    RCLCPP_INFO(log_, "--- prova trapano sul banco: punta da z %.3f a z %.3f ---",
      v.at(2), v.at(2) - dz);
    goFree("tcp_drill", above, "sopra il banco");
    line("tcp_drill", down, "banco: discesa");
    RCLCPP_INFO(log_, "    foratura simulata %.1f s", dwell);
    sleepSim(dwell);
    line("tcp_drill", above, "banco: risalita");
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger log_;
  MoveGroupInterface mgi_;
  PlanningSceneInterface psi_;
  std::map<std::string, rclcpp::Publisher<std_msgs::msg::Empty>::SharedPtr> pubs_;
  std::string attach_link_, flange_frame_, models_dir_, csv_path_, interface_, run_id_;
  std::vector<std::string> touch_links_;
  double clearance_{0.005}, approach_{0.05}, lift_{0.005}, settle_{0.5}, check_pause_{5.0};
  double release_gap_{0.001}, safe_z_{0.95}, retreat_dx_{-0.15}, joint_margin_{0.35};
  int ik_attempts_{20};
  double max_dev_thr_{1.0}, end_err_thr_{0.5};
  bool check_thr_{true};
  Eigen::Vector3d extract_{-0.08, 0.0, 0.0};
  LineMoveOptions line_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::NodeOptions opts;
  opts.automatically_declare_parameters_from_overrides(true);
  auto node = rclcpp::Node::make_shared("tool_change_test", opts);

  rclcpp::executors::SingleThreadedExecutor exec;
  exec.add_node(node);
  std::thread spinner([&exec]() {exec.spin();});

  int rc = 1;
  {
    ToolChangeTest test(node);
    rc = test.run();
  }
  rclcpp::shutdown();
  spinner.join();
  return rc;
}
