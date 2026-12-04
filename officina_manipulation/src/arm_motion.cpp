#include "officina_manipulation/arm_motion.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <map>
#include <stdexcept>
#include <thread>

#include <Eigen/Geometry>
#include <moveit/robot_state/robot_state.h>

namespace officina_manipulation
{

using moveit::planning_interface::MoveGroupInterface;

ArmMotion::ArmMotion(MoveGroupInterface & mgi, const rclcpp::Node::SharedPtr & node,
  const MotionOptions & opt)
: mgi_(mgi), node_(node), opt_(opt) {}

void ArmMotion::sleepSim(double sec) const
{
  const rclcpp::Time t0 = node_->now();
  while (rclcpp::ok() && (node_->now() - t0).seconds() < sec) {
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

std::vector<double> ArmMotion::namedJoints(const std::string & name)
{
  const std::map<std::string, double> values = mgi_.getNamedTargetValues(name);
  if (values.empty()) {
    throw std::runtime_error("posa con nome '" + name + "' non trovata nell'SRDF");
  }
  const auto * jmg = mgi_.getRobotModel()->getJointModelGroup(mgi_.getName());
  std::vector<double> q;
  for (const auto & var : jmg->getVariableNames()) {
    q.push_back(values.at(var));
  }
  return q;
}

std::vector<double> ArmMotion::ikFromSeed(const geometry_msgs::msg::Pose & pose,
  const std::string & eef, const std::vector<double> & seed) const
{
  moveit::core::RobotState state(mgi_.getRobotModel());
  state.setToDefaultValues();
  const auto * jmg = state.getJointModelGroup(mgi_.getName());
  state.setJointGroupPositions(jmg, seed);
  state.update();

  const double margin = opt_.joint_limit_margin;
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
  if (!state.setFromIK(jmg, pose, eef, 0.2, far_from_limits)) {
    throw std::runtime_error("IK senza soluzione lontana dai finecorsa per " + eef);
  }
  std::vector<double> q;
  state.copyJointGroupPositions(jmg, q);
  return q;
}

MotionResult ArmMotion::run(const std::string & label, const std::string & type,
  const std::function<void()> & set_target)
{
  MotionResult r;
  for (r.attempts = 1; r.attempts <= 2; ++r.attempts) {
    sleepSim(opt_.settle_time);                 // braccio fermo prima di pianificare
    mgi_.setStartStateToCurrentState();
    set_target();

    MoveGroupInterface::Plan plan;
    const auto w0 = std::chrono::steady_clock::now();
    const bool planned = static_cast<bool>(mgi_.plan(plan));
    r.plan_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - w0).count();
    if (!planned) {
      r.message = "pianificazione fallita";
      break;                                     // ripianificare uguale non cambia nulla
    }
    const rclcpp::Time t0 = node_->now();
    const bool executed = static_cast<bool>(mgi_.execute(plan));
    r.exec_s = (node_->now() - t0).seconds();
    if (executed) {
      r.ok = true;
      r.message = "OK";
      break;
    }
    // Esecuzione rifiutata prima ancora di muoversi: si riprova una volta (stato ripreso).
    if (r.exec_s < 0.2 && r.attempts == 1) {
      RCLCPP_WARN(node_->get_logger(), "[%s %s] esecuzione rifiutata subito: nuovo tentativo",
        type.c_str(), label.c_str());
      continue;
    }
    r.message = "esecuzione fallita";
    break;
  }
  mgi_.clearPoseTargets();
  r.attempts = std::min(r.attempts, 2);
  return r;
}

MotionResult ArmMotion::ptp(const std::vector<double> & joints, const std::string & label)
{
  auto r = run(label, "PTP", [&]() {
        if (opt_.transfer_pipeline == "ompl") {
          mgi_.setPlanningPipelineId("ompl");
          mgi_.setPlannerId("RRTConnectkConfigDefault");
        } else {
          mgi_.setPlanningPipelineId(opt_.pilz_pipeline);
          mgi_.setPlannerId("PTP");
        }
        mgi_.setMaxVelocityScalingFactor(opt_.ptp_velocity_scaling);
        mgi_.setMaxAccelerationScalingFactor(opt_.ptp_acceleration_scaling);
        mgi_.setJointValueTarget(joints);
      });
  if (r.ok) {
    sleepSim(opt_.settle_time);
    const auto q = mgi_.getCurrentJointValues();
    for (size_t i = 0; i < q.size() && i < joints.size(); ++i) {
      r.joint_err_deg = std::max(r.joint_err_deg, std::abs(q[i] - joints[i]) * 180.0 / M_PI);
    }
  }
  writeCsv(label, opt_.transfer_pipeline == "ompl" ? "OMPL" : "PTP", r);
  return r;
}

MotionResult ArmMotion::ptpNamed(const std::string & name, const std::string & label)
{
  return ptp(namedJoints(name), label);
}

MotionResult ArmMotion::lin(const std::string & eef, const geometry_msgs::msg::Pose & goal,
  const std::string & label)
{
  auto r = run(label, "LIN", [&]() {
        mgi_.setPlanningPipelineId(opt_.pilz_pipeline);
        mgi_.setPlannerId("LIN");
        mgi_.setMaxVelocityScalingFactor(opt_.lin_velocity_scaling);
        mgi_.setMaxAccelerationScalingFactor(opt_.lin_acceleration_scaling);
        mgi_.setEndEffectorLink(eef);
        mgi_.setPoseTarget(goal, eef);
      });
  if (r.ok) {
    sleepSim(opt_.settle_time);
    const auto cur = mgi_.getCurrentPose(eef).pose;
    const double dx = cur.position.x - goal.position.x;
    const double dy = cur.position.y - goal.position.y;
    const double dz = cur.position.z - goal.position.z;
    r.pos_err_mm = 1000.0 * std::sqrt(dx * dx + dy * dy + dz * dz);
    const Eigen::Quaterniond qc(cur.orientation.w, cur.orientation.x, cur.orientation.y,
      cur.orientation.z);
    const Eigen::Quaterniond qg(goal.orientation.w, goal.orientation.x, goal.orientation.y,
      goal.orientation.z);
    r.rot_err_deg = qc.angularDistance(qg) * 180.0 / M_PI;
  }
  writeCsv(label, "LIN", r);
  return r;
}

void ArmMotion::writeCsv(const std::string & label, const std::string & type,
  const MotionResult & r) const
{
  if (opt_.csv_path.empty()) {return;}
  std::string path = opt_.csv_path;
  if (path[0] == '~') {
    const char * home = std::getenv("HOME");
    path = std::string(home ? home : "") + path.substr(1);
  }
  const std::filesystem::path p(path);
  if (p.has_parent_path()) {std::filesystem::create_directories(p.parent_path());}
  const bool new_file = !std::filesystem::exists(p);
  std::ofstream f(path, std::ios::app);
  if (new_file) {
    f << "run,interface,label,type,ok,attempts,pos_err_mm,rot_err_deg,joint_err_deg,"
      "plan_s,exec_s\n";
  }
  f << opt_.run_id << ',' << opt_.interface << ',' << label << ',' << type << ','
    << (r.ok ? 1 : 0) << ',' << r.attempts << ',' << r.pos_err_mm << ',' << r.rot_err_deg << ','
    << r.joint_err_deg << ',' << r.plan_s << ',' << r.exec_s << '\n';
}

}  // namespace officina_manipulation
