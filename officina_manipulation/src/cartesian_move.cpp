#include "officina_manipulation/cartesian_move.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>
#include <vector>

#include <moveit/robot_trajectory/robot_trajectory.h>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.h>

namespace officina_manipulation
{

using moveit::planning_interface::MoveGroupInterface;

LineMoveResult linearMoveTo(
  MoveGroupInterface & mgi, const rclcpp::Node::SharedPtr & node,
  const std::string & eef, const geometry_msgs::msg::Pose & goal, const LineMoveOptions & opt)
{
  LineMoveResult r;
  mgi.setEndEffectorLink(eef);

  // A: posa attuale (misurata) dell'end effector in world; B: goal assoluto.
  const geometry_msgs::msg::Pose start = mgi.getCurrentPose(eef).pose;
  const Eigen::Vector3d A(start.position.x, start.position.y, start.position.z);
  const Eigen::Vector3d B(goal.position.x, goal.position.y, goal.position.z);
  const Eigen::Vector3d delta = B - A;
  const Eigen::Quaterniond qg(goal.orientation.w, goal.orientation.x, goal.orientation.y,
    goal.orientation.z);
  r.length_mm = 1000.0 * delta.norm();

  // 1. percorso cartesiano
  moveit_msgs::msg::RobotTrajectory traj;
  r.fraction = mgi.computeCartesianPath({goal}, opt.eef_step, opt.jump_threshold, traj,
      opt.avoid_collisions);
  if (r.fraction < 1.0 - 1e-6) {
    r.message = "computeCartesianPath: fraction < 1";
    return r;
  }

  // 2. ri-temporizzazione (TOTG) con gli scaling dei tratti cartesiani
  auto ref_state = mgi.getCurrentState(1.0);
  if (!ref_state) {
    r.message = "stato corrente non disponibile";
    return r;
  }
  robot_trajectory::RobotTrajectory rt(mgi.getRobotModel(), mgi.getName());
  rt.setRobotTrajectoryMsg(*ref_state, traj);
  // path_tolerance 1e-3 rad (default 0.1 smusserebbe gli spigoli tra i punti -> TCP fuori retta),
  // ricampionamento a 0.01 s.
  trajectory_processing::TimeOptimalTrajectoryGeneration totg(0.001, 0.01);
  if (!totg.computeTimeStamps(rt, opt.velocity_scaling, opt.acceleration_scaling)) {
    r.message = "TOTG fallita";
    return r;
  }
  rt.getRobotTrajectoryMsg(traj);
  r.n_waypoints = traj.joint_trajectory.points.size();

  // 3. esecuzione + campionamento del TCP in parallelo
  std::vector<Eigen::Isometry3d> samples;
  std::mutex mtx;
  std::atomic<bool> running{true};
  auto sample_once = [&]() {
      auto s = mgi.getCurrentState(0.05);
      if (s) {
        const Eigen::Isometry3d T = s->getGlobalLinkTransform(eef);  // radice URDF = world
        std::lock_guard<std::mutex> lk(mtx);
        samples.push_back(T);
      }
    };
  std::thread sampler([&]() {
      while (running) {
        sample_once();
        std::this_thread::sleep_for(std::chrono::duration<double>(opt.sample_period));
      }
    });

  const rclcpp::Time t0 = node->now();
  const bool exec_ok = static_cast<bool>(mgi.execute(traj));
  r.duration_s = (node->now() - t0).seconds();
  running = false;
  sampler.join();
  sample_once();  // posa finale a robot fermo

  if (!exec_ok) {
    r.message = "esecuzione fallita";
    return r;
  }

  // 4. metriche: distanza dalla retta A-B (proiezione limitata al segmento)
  const double L = delta.norm();
  const Eigen::Vector3d u = L > 1e-9 ? Eigen::Vector3d(delta / L) : Eigen::Vector3d::Zero();
  double sum_sq = 0.0;
  for (const auto & T : samples) {
    const Eigen::Vector3d p = T.translation();
    const double t = std::clamp((p - A).dot(u), 0.0, L);
    const double d = (p - (A + t * u)).norm();
    r.max_dev_mm = std::max(r.max_dev_mm, 1000.0 * d);
    sum_sq += d * d;
    const Eigen::Quaterniond q(T.rotation());
    r.max_rot_deg = std::max(r.max_rot_deg, q.angularDistance(qg) * 180.0 / M_PI);
  }
  r.n_samples = samples.size();
  if (r.n_samples > 0) {
    r.rms_dev_mm = 1000.0 * std::sqrt(sum_sq / static_cast<double>(r.n_samples));
    r.end_err_mm = 1000.0 * (samples.back().translation() - B).norm();
  }
  r.ok = true;
  r.message = "OK";
  return r;
}

void appendCsv(const std::string & path_in, const std::string & run_id,
  const std::string & interface, const std::string & label, const std::string & eef,
  const LineMoveResult & r)
{
  std::string path = path_in;
  if (!path.empty() && path[0] == '~') {
    const char * home = std::getenv("HOME");
    path = std::string(home ? home : "") + path.substr(1);
  }
  const std::filesystem::path p(path);
  if (p.has_parent_path()) {
    std::filesystem::create_directories(p.parent_path());
  }
  const bool new_file = !std::filesystem::exists(p);
  std::ofstream f(path, std::ios::app);
  if (new_file) {
    f << "run,interface,label,eef,ok,fraction,n_waypoints,n_samples,length_mm,"
      "max_dev_mm,rms_dev_mm,end_err_mm,max_rot_deg,duration_s\n";
  }
  f << run_id << ',' << interface << ',' << label << ',' << eef << ',' << (r.ok ? 1 : 0) << ','
    << r.fraction << ',' << r.n_waypoints << ',' << r.n_samples << ',' << r.length_mm << ','
    << r.max_dev_mm << ',' << r.rms_dev_mm << ',' << r.end_err_mm << ',' << r.max_rot_deg << ','
    << r.duration_s << '\n';
}

}  // namespace officina_manipulation
