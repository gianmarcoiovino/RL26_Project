// pd_gravity_controller (Step 4a.6.1): PD con compensazione di gravita' sulla configurazione
// di arrivo, per l'iiwa in effort.
//
//   tau = Kp (q_d - q) - Kd qdot + g(q_d)
//
// - g(q_d) si calcola con KDL UNA volta per ogni nuovo target (e a ogni attach/detach della
//   lamiera), non nell'anello: nell'anello restano un PD e un vettore costante.
// - Stabilita' (regolazione): asintotica se min(Kp) > alfa, con alfa = max ||dg/dq||
//   (alfa si stima con gravity_check).
// - Anello guidato da /joint_states (pubblicato dal joint_state_broadcaster a ogni ciclo del
//   controller_manager, 500 Hz simulati): niente timer, il calcolo segue la simulazione.
// - Coppie su effort_controllers/JointGroupEffortController (topic <controller>/commands),
//   saturate alla coppia massima dell'URDF.
// - Lamiera: su /iiwa/workpiece/attach la massa entra nel modello (baricentro nel frame
//   tool0), su /detach esce (decisione 7).
// - ~/holding (Bool, latched): true quando il braccio e' rimasto fermo sul target iniziale
//   per holding_time secondi simulati (allo spawn e' in home ma sta gia' cadendo). props_manager lo aspetta prima di creare la lamiera (allo spawn il braccio
//   cade finche' il PD non comanda).
// - ~/target (JointState, posizioni nell'ordine dei giunti o per nome): nuovo target di
//   regolazione. Serve alla taratura (4a.6.2); dal 4a.6.3 i target arrivano da MoveIt.
#include <algorithm>
#include <cmath>
#include <memory>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <std_msgs/msg/string.hpp>

#include "officina_control/gravity_model.hpp"

using std::placeholders::_1;

namespace
{
std::string fmt(const Eigen::VectorXd & v, int prec = 2)
{
  std::ostringstream s;
  s.setf(std::ios::fixed);
  s.precision(prec);
  s << '[';
  for (Eigen::Index i = 0; i < v.size(); ++i) {s << (i ? ", " : "") << v(i);}
  s << ']';
  return s.str();
}
}  // namespace

class PdGravityController : public rclcpp::Node
{
public:
  PdGravityController()
  : Node("pd_gravity_controller")
  {
    joints_ = declare_parameter("joints", std::vector<std::string>{});
    base_link_ = declare_parameter("base_link", std::string("world"));
    tip_link_ = declare_parameter("tip_link", std::string("tool0"));
    const auto kp = declare_parameter("kp", std::vector<double>{});
    const auto kd = declare_parameter("kd", std::vector<double>{});
    const auto q0 = declare_parameter("initial_target", std::vector<double>{});   // dal launch
    effort_scale_ = declare_parameter("effort_limit_scale", 1.0);
    payload_mass_ = declare_parameter("payload_mass", 0.0);
    const auto com = declare_parameter("payload_com", std::vector<double>{0.0, 0.0, 0.0});
    hold_pos_tol_ = declare_parameter("holding_pos_tol", 0.01);
    hold_vel_tol_ = declare_parameter("holding_vel_tol", 0.05);
    hold_time_ = declare_parameter("holding_time", 1.0);
    const auto cmd_topic = declare_parameter("command_topic",
                                             std::string("/iiwa_effort_controller/commands"));
    const auto attach_topic = declare_parameter("attach_topic",
                                                std::string("/iiwa/workpiece/attach"));
    const auto detach_topic = declare_parameter("detach_topic",
                                                std::string("/iiwa/workpiece/detach"));

    const auto n = joints_.size();
    if (n == 0 || kp.size() != n || kd.size() != n || q0.size() != n || com.size() != 3) {
      throw std::runtime_error("parametri incoerenti: joints, kp, kd, initial_target (n) e "
                               "payload_com (3)");
    }
    kp_ = Eigen::Map<const Eigen::VectorXd>(kp.data(), n);
    kd_ = Eigen::Map<const Eigen::VectorXd>(kd.data(), n);
    q_d_ = Eigen::Map<const Eigen::VectorXd>(q0.data(), n);
    payload_com_ = Eigen::Vector3d(com[0], com[1], com[2]);
    q_.setZero(n);
    qdot_.setZero(n);
    idx_.assign(n, -1);

    cmd_pub_ = create_publisher<std_msgs::msg::Float64MultiArray>(cmd_topic, 10);
    holding_pub_ = create_publisher<std_msgs::msg::Bool>(
        "~/holding", rclcpp::QoS(1).reliable().transient_local());

    // URDF dallo stesso robot_state_publisher che lo da' a Gazebo (topic latched).
    desc_sub_ = create_subscription<std_msgs::msg::String>(
        "/robot_description", rclcpp::QoS(1).reliable().transient_local(),
        std::bind(&PdGravityController::onDescription, this, _1));
    js_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "/joint_states", rclcpp::QoS(10), std::bind(&PdGravityController::onJointState, this, _1));
    target_sub_ = create_subscription<sensor_msgs::msg::JointState>(
        "~/target", 10, std::bind(&PdGravityController::onTarget, this, _1));
    attach_sub_ = create_subscription<std_msgs::msg::Empty>(
        attach_topic, 10, [this](std_msgs::msg::Empty::ConstSharedPtr) {setPayload(true);});
    detach_sub_ = create_subscription<std_msgs::msg::Empty>(
        detach_topic, 10, [this](std_msgs::msg::Empty::ConstSharedPtr) {setPayload(false);});

    RCLCPP_INFO(get_logger(), "Kp %s", fmt(kp_, 1).c_str());
    RCLCPP_INFO(get_logger(), "Kd %s", fmt(kd_, 1).c_str());
    RCLCPP_INFO(get_logger(), "target iniziale %s; attendo /robot_description...",
                fmt(q_d_, 3).c_str());
  }

private:
  void onDescription(const std_msgs::msg::String::ConstSharedPtr msg)
  {
    if (model_ready_) {return;}
    std::string err;
    if (!model_.init(msg->data, base_link_, tip_link_, err)) {
      RCLCPP_ERROR(get_logger(), "modello KDL: %s", err.c_str());
      return;
    }
    if (model_.size() != joints_.size()) {
      RCLCPP_ERROR(get_logger(), "la catena %s -> %s ha %zu giunti, attesi %zu",
                   base_link_.c_str(), tip_link_.c_str(), model_.size(), joints_.size());
      return;
    }
    tau_max_.resize(static_cast<Eigen::Index>(joints_.size()));
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      if (model_.joints()[i].name != joints_[i]) {
        RCLCPP_ERROR(get_logger(), "ordine dei giunti: KDL %s, parametro %s",
                     model_.joints()[i].name.c_str(), joints_[i].c_str());
        return;
      }
      tau_max_(static_cast<Eigen::Index>(i)) = effort_scale_ * model_.joints()[i].effort;
    }
    model_ready_ = true;
    updateGravityTarget("target iniziale");
    RCLCPP_INFO(get_logger(), "coppie massime (URDF x %.2f) %s", effort_scale_,
                fmt(tau_max_, 0).c_str());
  }

  // Anello di controllo: un comando per ogni /joint_states.
  void onJointState(const sensor_msgs::msg::JointState::ConstSharedPtr msg)
  {
    if (!model_ready_) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                           "modello non pronto: nessuna coppia comandata");
      return;
    }
    if (!mapIndices(*msg)) {return;}
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const auto k = static_cast<std::size_t>(idx_[i]);
      q_(static_cast<Eigen::Index>(i)) = msg->position[k];
      qdot_(static_cast<Eigen::Index>(i)) = k < msg->velocity.size() ? msg->velocity[k] : 0.0;
    }

    const Eigen::VectorXd e = q_d_ - q_;
    Eigen::VectorXd tau = kp_.cwiseProduct(e) - kd_.cwiseProduct(qdot_) + g_d_;
    tau = tau.cwiseMax(-tau_max_).cwiseMin(tau_max_);

    std_msgs::msg::Float64MultiArray cmd;
    cmd.data.assign(tau.data(), tau.data() + tau.size());
    cmd_pub_->publish(cmd);

    if (!holding_sent_) {
      const double t = rclcpp::Time(msg->header.stamp).seconds();
      if (e.cwiseAbs().maxCoeff() < hold_pos_tol_ && qdot_.cwiseAbs().maxCoeff() < hold_vel_tol_) {
        if (hold_since_ < 0.0) {hold_since_ = t;}
        if (t - hold_since_ >= hold_time_) {
          std_msgs::msg::Bool b;
          b.data = true;
          holding_pub_->publish(b);
          holding_sent_ = true;
          RCLCPP_INFO(get_logger(), "braccio fermo sul target da %.1f s: errore max %.5f rad, "
                      "coppia %s Nm", hold_time_, e.cwiseAbs().maxCoeff(), fmt(tau, 1).c_str());
        }
      } else {
        hold_since_ = -1.0;
      }
    }
  }

  void onTarget(const sensor_msgs::msg::JointState::ConstSharedPtr msg)
  {
    Eigen::VectorXd q = q_d_;
    if (msg->name.empty()) {
      if (msg->position.size() != joints_.size()) {
        RCLCPP_ERROR(get_logger(), "target senza nomi: servono %zu posizioni", joints_.size());
        return;
      }
      q = Eigen::Map<const Eigen::VectorXd>(msg->position.data(),
                                            static_cast<Eigen::Index>(joints_.size()));
    } else {
      for (std::size_t k = 0; k < msg->name.size() && k < msg->position.size(); ++k) {
        const auto it = std::find(joints_.begin(), joints_.end(), msg->name[k]);
        if (it != joints_.end()) {q(it - joints_.begin()) = msg->position[k];}
      }
    }
    q_d_ = q;
    updateGravityTarget("nuovo target");
  }

  void setPayload(bool attached)
  {
    if (!model_ready_) {return;}
    model_.setPayload(attached ? payload_mass_ : 0.0, payload_com_);
    updateGravityTarget(attached ? "lamiera agganciata" : "lamiera sganciata");
  }

  // g(q_d): una chiamata a KDL per target.
  void updateGravityTarget(const char * why)
  {
    if (!model_ready_) {return;}
    g_d_ = model_.gravity(q_d_);
    RCLCPP_INFO(get_logger(), "%s: q_d %s, g(q_d) %s Nm (carico %.2f kg)", why,
                fmt(q_d_, 3).c_str(), fmt(g_d_, 2).c_str(), model_.payloadMass());
  }

  bool mapIndices(const sensor_msgs::msg::JointState & msg)
  {
    if (idx_[0] >= 0 && static_cast<std::size_t>(idx_[0]) < msg.name.size() &&
        msg.name[static_cast<std::size_t>(idx_[0])] == joints_[0])
    {
      return true;   // stesso ordine del messaggio precedente
    }
    for (std::size_t i = 0; i < joints_.size(); ++i) {
      const auto it = std::find(msg.name.begin(), msg.name.end(), joints_[i]);
      if (it == msg.name.end() || static_cast<std::size_t>(it - msg.name.begin()) >=
          msg.position.size())
      {
        RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "giunto %s assente in /joint_states",
                             joints_[i].c_str());
        idx_[0] = -1;
        return false;
      }
      idx_[i] = static_cast<int>(it - msg.name.begin());
    }
    return true;
  }

  std::vector<std::string> joints_;
  std::string base_link_, tip_link_;
  Eigen::VectorXd kp_, kd_, q_d_, g_d_, q_, qdot_, tau_max_;
  Eigen::Vector3d payload_com_;
  double effort_scale_{1.0}, payload_mass_{0.0}, hold_pos_tol_{0.01}, hold_vel_tol_{0.05},
    hold_time_{1.0}, hold_since_{-1.0};
  std::vector<int> idx_;
  officina_control::GravityModel model_;
  bool model_ready_{false}, holding_sent_{false};

  rclcpp::Publisher<std_msgs::msg::Float64MultiArray>::SharedPtr cmd_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr holding_pub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr desc_sub_;
  rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr js_sub_, target_sub_;
  rclcpp::Subscription<std_msgs::msg::Empty>::SharedPtr attach_sub_, detach_sub_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PdGravityController>());
  rclcpp::shutdown();
  return 0;
}
