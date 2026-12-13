// ros2_control hardware for the ABB IRB1520ID camera-scan simulation.
//
// Same role as mujoco_ros2_control (not installable here without sudo): the controller manager writes
// position+velocity references (the interfaces of an ABB EGM driver), this component integrates MuJoCo with
// mj_step at the model time step and reports MEASURED joint positions/velocities. Inside the "hardware",
// joint torques are PD + bias (gravity/Coriolis), clipped to the assumed motor limits, as in simulate.py.
// Swapping to the real robot = replacing <plugin> in the URDF <ros2_control> tag with the ABB driver.
#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <mujoco/mujoco.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace abb_mujoco_hardware {
using CallbackReturn = rclcpp_lifecycle::node_interfaces::LifecycleNodeInterface::CallbackReturn;
using hardware_interface::return_type;

static std::vector<double> parse(const std::string& s) {
  std::vector<double> v; std::istringstream in(s); double x; while (in >> x) v.push_back(x); return v;
}

class MujocoSystem : public hardware_interface::SystemInterface {
public:
  ~MujocoSystem() override { write_report(); if (d_) mj_deleteData(d_); if (m_) mj_deleteModel(m_); }

  CallbackReturn on_init(const hardware_interface::HardwareComponentInterfaceParams& params) override {
    if (SystemInterface::on_init(params) != CallbackReturn::SUCCESS) return CallbackReturn::ERROR;
    const auto& hp = info_.hardware_parameters;
    char err[1000] = "";
    m_ = mj_loadXML(hp.at("mjcf_path").c_str(), nullptr, err, sizeof(err));
    if (!m_) { RCLCPP_ERROR(get_logger(), "MuJoCo load failed: %s", err); return CallbackReturn::ERROR; }
    d_ = mj_makeData(m_);
    kp_ = parse(hp.at("kp")); kd_ = parse(hp.at("kd"));
    if (hp.count("report_path")) report_path_ = hp.at("report_path");
    const size_t n = info_.joints.size();
    if (kp_.size() != n || kd_.size() != n) { RCLCPP_ERROR(get_logger(), "kp/kd size mismatch"); return CallbackReturn::ERROR; }
    for (const auto& j : info_.joints) {
      int id = mj_name2id(m_, mjOBJ_JOINT, j.name.c_str());
      int act = mj_name2id(m_, mjOBJ_ACTUATOR, (j.name + "_torque").c_str());
      if (id < 0 || act < 0) { RCLCPP_ERROR(get_logger(), "joint/actuator %s missing in MJCF", j.name.c_str()); return CallbackReturn::ERROR; }
      qadr_.push_back(m_->jnt_qposadr[id]); dadr_.push_back(m_->jnt_dofadr[id]); act_.push_back(act);
      double q0 = 0.0;
      for (const auto& si : j.state_interfaces)
        if (si.name == hardware_interface::HW_IF_POSITION && !si.initial_value.empty()) q0 = std::stod(si.initial_value);
      d_->qpos[qadr_.back()] = q0;  // initial condition only; afterwards q comes from integration
      lo_.push_back(m_->jnt_range[2 * id]); hi_.push_back(m_->jnt_range[2 * id + 1]);
    }
    mj_forward(m_, d_);
    q_cmd_.assign(n, NAN); v_cmd_.assign(n, 0.0);
    max_tau_ratio_.assign(n, 0.0);
    RCLCPP_INFO(get_logger(), "MuJoCo %s loaded: nq=%d, dt=%.4f s", mj_versionString(), m_->nq, m_->opt.timestep);
    return CallbackReturn::SUCCESS;
  }

  CallbackReturn on_activate(const rclcpp_lifecycle::State&) override {
    for (size_t i = 0; i < qadr_.size(); ++i) { q_cmd_[i] = d_->qpos[qadr_[i]]; v_cmd_[i] = 0.0; }
    publish_state();
    return CallbackReturn::SUCCESS;
  }

  return_type read(const rclcpp::Time&, const rclcpp::Duration& period) override {
    acc_ += std::clamp(period.seconds(), 0.0, 0.05);  // guard against long stalls
    const double dt = m_->opt.timestep;
    while (acc_ >= dt) { step(); acc_ -= dt; }
    publish_state();
    return return_type::OK;
  }

  return_type write(const rclcpp::Time&, const rclcpp::Duration&) override {
    for (size_t i = 0; i < info_.joints.size(); ++i) {
      const auto& name = info_.joints[i].name;
      double q = get_command<double>(name + "/" + hardware_interface::HW_IF_POSITION);
      double v = get_command<double>(name + "/" + hardware_interface::HW_IF_VELOCITY);
      if (std::isfinite(q)) q_cmd_[i] = q;
      v_cmd_[i] = std::isfinite(v) ? v : 0.0;
    }
    return return_type::OK;
  }

private:
  void step() {
    for (size_t i = 0; i < qadr_.size(); ++i) {
      double tau = kp_[i] * (q_cmd_[i] - d_->qpos[qadr_[i]]) + kd_[i] * (v_cmd_[i] - d_->qvel[dadr_[i]]) + d_->qfrc_bias[dadr_[i]];
      double lim = m_->actuator_ctrlrange[2 * act_[i] + 1];
      if (std::abs(tau) > lim) ++saturated_steps_;
      max_tau_ratio_[i] = std::max(max_tau_ratio_[i], std::abs(tau) / lim);
      d_->ctrl[act_[i]] = std::clamp(tau, -lim, lim);
    }
    mj_step(m_, d_);
    ++steps_;
    bool robot_contact = false;
    for (int c = 0; c < d_->ncon; ++c) {
      for (int g : {d_->contact[c].geom1, d_->contact[c].geom2}) {
        const char* nm = mj_id2name(m_, mjOBJ_GEOM, g);
        if (nm && (std::string(nm).rfind("link_", 0) == 0 || std::string(nm).rfind("camera_", 0) == 0 ||
                   std::string(nm).rfind("base_link", 0) == 0)) robot_contact = true;
      }
    }
    if (robot_contact) {
      ++contact_steps_;
      RCLCPP_WARN_THROTTLE(get_logger(), *clock_, 1000, "robot contact in MuJoCo at t=%.3f", d_->time);
    }
    for (size_t i = 0; i < qadr_.size(); ++i)
      if (d_->qpos[qadr_[i]] < lo_[i] - 1e-6 || d_->qpos[qadr_[i]] > hi_[i] + 1e-6) { ++bound_steps_; break; }
  }

  void publish_state() {
    for (size_t i = 0; i < qadr_.size(); ++i) {
      const auto& name = info_.joints[i].name;
      set_state(name + "/" + hardware_interface::HW_IF_POSITION, d_->qpos[qadr_[i]]);
      set_state(name + "/" + hardware_interface::HW_IF_VELOCITY, d_->qvel[dadr_[i]]);
    }
  }

  void write_report() {
    if (report_path_.empty() || !m_) return;
    std::ofstream f(report_path_);
    f << "{\"backend\":\"abb_mujoco_hardware/MujocoSystem\",\"mujoco_version\":\"" << mj_versionString()
      << "\",\"physics_steps\":" << steps_ << ",\"sim_time_s\":" << d_->time << ",\"timestep_s\":" << m_->opt.timestep
      << ",\"robot_contact_steps\":" << contact_steps_ << ",\"torque_saturated_steps\":" << saturated_steps_
      << ",\"joint_bound_violation_steps\":" << bound_steps_ << ",\"max_torque_ratio\":[";
    for (size_t i = 0; i < max_tau_ratio_.size(); ++i) f << (i ? "," : "") << max_tau_ratio_[i];
    f << "],\"note\":\"PD+bias torques with estimated dynamics; not ABB servo behaviour\"}\n";
  }

  mjModel* m_ = nullptr; mjData* d_ = nullptr;
  std::vector<int> qadr_, dadr_, act_;
  std::vector<double> kp_, kd_, q_cmd_, v_cmd_, lo_, hi_, max_tau_ratio_;
  double acc_ = 0.0;
  long steps_ = 0, contact_steps_ = 0, saturated_steps_ = 0, bound_steps_ = 0;
  std::string report_path_;
  rclcpp::Clock::SharedPtr clock_ = std::make_shared<rclcpp::Clock>(RCL_STEADY_TIME);
};

}  // namespace abb_mujoco_hardware

PLUGINLIB_EXPORT_CLASS(abb_mujoco_hardware::MujocoSystem, hardware_interface::SystemInterface)
