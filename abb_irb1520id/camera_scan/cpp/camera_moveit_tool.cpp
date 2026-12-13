// MoveIt 2 batch tool for the ABB IRB1520ID camera scan (in-process, headless, deterministic seeds).
//
//  mode=evaluate     : multi-seed KDL IK at the camera_optical frame (+ analytic seeds supplied by Python),
//                      FK check, bounds, collision + minimum distance, scaled Jacobian metrics.
//  mode=transitions  : joint-space planning with MoveIt planning pipelines (Pilz PTP, then OMPL RRTConnect),
//                      time parameterization (TOTG, optional Ruckig), dense validation of the timed result.
//
// Request/response are JSON files (request parsed with yaml-cpp; JSON is valid YAML).
// Units: m, rad, s. Jacobian rows [v; omega] in the base frame at the camera_optical origin.
#include <rclcpp/rclcpp.hpp>
#include <moveit/robot_model_loader/robot_model_loader.hpp>
#include <moveit/planning_scene/planning_scene.hpp>
#include <moveit/planning_pipeline/planning_pipeline.hpp>
#include <moveit/robot_trajectory/robot_trajectory.hpp>
#include <moveit/trajectory_processing/time_optimal_trajectory_generation.hpp>
#include <moveit/trajectory_processing/ruckig_traj_smoothing.hpp>
#include <moveit/kinematic_constraints/utils.hpp>
#include <moveit/robot_state/conversions.hpp>
#include <moveit_msgs/msg/collision_object.hpp>
#include <yaml-cpp/yaml.h>
#include <Eigen/Geometry>
#include <Eigen/SVD>
#include <chrono>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <sstream>

using State = moveit::core::RobotState;
using Vec = std::vector<double>;

namespace {

std::string num(double v) {
  if (!std::isfinite(v)) return "null";
  std::ostringstream s; s << std::setprecision(12) << v; return s.str();
}
std::string arr(const Vec& v) {
  std::string out = "[";
  for (size_t i = 0; i < v.size(); ++i) out += (i ? "," : "") + num(v[i]);
  return out + "]";
}
std::string esc(const std::string& s) {
  std::string o; for (char c : s) { if (c == '"' || c == '\\') o += '\\'; o += c; } return o;
}
Vec vec(const YAML::Node& n) { Vec v; for (const auto& x : n) v.push_back(x.as<double>()); return v; }

struct Metrics {
  bool bounds = false, collision = false; double clearance = 0, self_clearance = 0, sigma = 0, kappa = 0, margin = 0;
  double fk_pos = 0, fk_rot = 0; std::string contact, nearest_world, nearest_self;
};

class Tool {
public:
  Tool(const rclcpp::Node::SharedPtr& node, const YAML::Node& req) : node_(node), req_(req) {
    loader_ = std::make_shared<robot_model_loader::RobotModelLoader>(node_, "robot_description");
    model_ = loader_->getModel();
    if (!model_) throw std::runtime_error("robot model not loaded");
    group_ = model_->getJointModelGroup(req["group"].as<std::string>("abb_camera"));
    tip_ = model_->getLinkModel(req["tip"].as<std::string>("camera_optical"));
    if (!group_ || !tip_ || !group_->getSolverInstance()) throw std::runtime_error("no group/tip/IK solver");
    scene_ = std::make_shared<planning_scene::PlanningScene>(model_);
    for (const auto& b : req["boxes"]) add_box(b);
    L_ = req["jacobian_L_m"].as<double>(1.5);
  }

  void add_box(const YAML::Node& b) {
    moveit_msgs::msg::CollisionObject obj; obj.id = b["name"].as<std::string>();
    obj.header.frame_id = model_->getModelFrame(); obj.operation = obj.ADD;
    shape_msgs::msg::SolidPrimitive shape; shape.type = shape.BOX;
    Vec s = vec(b["size_m"]); shape.dimensions = {s[0], s[1], s[2]};
    Eigen::Matrix4d T; int k = 0;
    for (const auto& row : b["T_world_box"]) { int c = 0; for (const auto& x : row) T(k, c++) = x.as<double>(); ++k; }
    Eigen::Quaterniond q(Eigen::Matrix3d(T.block<3, 3>(0, 0)));
    geometry_msgs::msg::Pose p; p.position.x = T(0, 3); p.position.y = T(1, 3); p.position.z = T(2, 3);
    p.orientation.x = q.x(); p.orientation.y = q.y(); p.orientation.z = q.z(); p.orientation.w = q.w();
    obj.primitives.push_back(shape); obj.primitive_poses.push_back(p);
    if (!scene_->processCollisionObjectMsg(obj)) throw std::runtime_error("box rejected: " + obj.id);
  }

  Metrics metrics(State& st, const Eigen::Isometry3d* target = nullptr) {
    Metrics m; st.update();
    m.bounds = st.satisfiesBounds(group_);
    collision_detection::CollisionRequest creq; creq.contacts = true; creq.max_contacts = 1;
    collision_detection::CollisionResult cres;
    scene_->checkCollision(creq, cres, st);  // whole robot: self + world, padded ACM
    m.collision = cres.collision;
    if (cres.collision && !cres.contacts.empty()) m.contact = cres.contacts.begin()->first.first + "|" + cres.contacts.begin()->first.second;
    collision_detection::DistanceRequest dreq; dreq.acm = &scene_->getAllowedCollisionMatrix(); dreq.enableGroup(model_);
    collision_detection::DistanceResult wres, sres;
    scene_->getCollisionEnv()->distanceRobot(dreq, wres, st);   // robot vs. world (table, plate, obstacles)
    scene_->getCollisionEnv()->distanceSelf(dreq, sres, st);    // robot vs. itself (non-adjacent links)
    m.clearance = m.collision ? 0.0 : wres.minimum_distance.distance;
    m.self_clearance = m.collision ? 0.0 : sres.minimum_distance.distance;
    m.nearest_world = wres.minimum_distance.link_names[0] + "|" + wres.minimum_distance.link_names[1];
    m.nearest_self = sres.minimum_distance.link_names[0] + "|" + sres.minimum_distance.link_names[1];
    Eigen::MatrixXd J; st.getJacobian(group_, tip_, Eigen::Vector3d::Zero(), J);
    J.topRows(3) /= L_;
    auto sv = J.jacobiSvd().singularValues();
    m.sigma = sv.minCoeff(); m.kappa = sv.maxCoeff() / std::max(m.sigma, 1e-300);
    Vec q; st.copyJointGroupPositions(group_, q); m.margin = 1e9;
    const auto& vars = group_->getVariableNames();
    for (size_t i = 0; i < q.size(); ++i) {
      const auto& b = model_->getVariableBounds(vars[i]);
      m.margin = std::min({m.margin, q[i] - b.min_position_, b.max_position_ - q[i]});
    }
    if (target) {
      const auto& T = st.getGlobalLinkTransform(tip_);
      m.fk_pos = (T.translation() - target->translation()).norm();
      m.fk_rot = Eigen::Quaterniond(T.linear()).angularDistance(Eigen::Quaterniond(target->linear()));
    }
    return m;
  }

  static std::string metrics_json(const Metrics& m) {
    return "\"within_bounds\":" + std::string(m.bounds ? "true" : "false") + ",\"collision\":" + (m.collision ? "true" : "false") +
           ",\"contact\":\"" + esc(m.contact) + "\",\"clearance_m\":" + num(m.clearance) + ",\"self_clearance_m\":" + num(m.self_clearance) +
           ",\"nearest_world\":\"" + esc(m.nearest_world) + "\",\"nearest_self\":\"" + esc(m.nearest_self) + "\"" +
           ",\"sigma_min_scaled\":" + num(m.sigma) +
           ",\"kappa_scaled\":" + num(m.kappa) + ",\"joint_margin_rad\":" + num(m.margin) + ",\"fk_position_error_m\":" + num(m.fk_pos) +
           ",\"fk_orientation_error_rad\":" + num(m.fk_rot);
  }

  std::string evaluate() {
    const int n_random = req_["kdl_random_seeds"].as<int>(16);
    const double timeout = req_["kdl_timeout_s"].as<double>(0.01);
    const double tol = req_["dedupe_tol_rad"].as<double>(0.002);
    const double fk_tol_m = req_["fk_tol_m"].as<double>(1e-5), fk_tol_r = req_["fk_tol_rad"].as<double>(1e-4);
    random_numbers::RandomNumberGenerator rng(req_["seed"].as<unsigned>(1));
    std::ostringstream out; out << "{\"mode\":\"evaluate\",\"tip\":\"" << tip_->getName() << "\",\"jacobian_L_m\":" << L_ << ",\"poses\":[";
    bool first_pose = true;
    for (const auto& p : req_["poses"]) {
      Eigen::Matrix4d M; int k = 0;
      for (const auto& row : p["T"]) { int c = 0; for (const auto& x : row) M(k, c++) = x.as<double>(); ++k; }
      Eigen::Isometry3d T(M);
      std::vector<std::pair<Vec, std::string>> sols;
      auto add = [&](const Vec& q, const std::string& src) {
        for (auto& s : sols) {
          double d = 0; for (size_t i = 0; i < q.size(); ++i) d = std::max(d, std::abs(q[i] - s.first[i]));
          if (d < tol) { if (s.second.find(src) == std::string::npos) s.second += "+" + src; return; }
        }
        sols.push_back({q, src});
      };
      State st(model_); st.setToDefaultValues();
      int analytic_ok = 0, kdl_ok = 0;
      for (const auto& s : p["seeds"]) {  // analytic candidates: verify, polish with KDL from the same seed
        Vec q = vec(s); st.setJointGroupPositions(group_, q); st.update();
        Metrics m = metrics(st, &T);
        if (m.fk_pos < fk_tol_m && m.fk_rot < fk_tol_r) { add(q, "analytic"); ++analytic_ok; continue; }
        if (st.setFromIK(group_, T, tip_->getName(), timeout)) { Vec r; st.copyJointGroupPositions(group_, r); add(r, "analytic_kdl"); ++analytic_ok; }
      }
      for (int i = 0; i < n_random; ++i) {
        st.setToRandomPositions(group_, rng); st.update();
        if (st.setFromIK(group_, T, tip_->getName(), timeout)) { Vec r; st.copyJointGroupPositions(group_, r); add(r, "kdl"); ++kdl_ok; }
      }
      out << (first_pose ? "" : ",") << "{\"id\":\"" << esc(p["id"].as<std::string>()) << "\",\"analytic_verified\":" << analytic_ok
          << ",\"kdl_converged\":" << kdl_ok << ",\"kdl_attempts\":" << n_random << ",\"solutions\":[";
      first_pose = false;
      for (size_t i = 0; i < sols.size(); ++i) {
        st.setJointGroupPositions(group_, sols[i].first); Metrics m = metrics(st, &T);
        out << (i ? "," : "") << "{\"q\":" << arr(sols[i].first) << ",\"source\":\"" << sols[i].second << "\"," << metrics_json(m) << "}";
      }
      out << "]}";
    }
    out << "],\"states\":[";
    bool first = true;
    for (const auto& s : req_["states"]) {
      State st(model_); st.setToDefaultValues(); Vec q = vec(s); st.setJointGroupPositions(group_, q);
      Metrics m = metrics(st);
      const auto& T = st.getGlobalLinkTransform(tip_);
      Eigen::Matrix4d M = T.matrix();
      Vec flat(M.data(), M.data() + 16);  // column-major
      out << (first ? "" : ",") << "{\"q\":" << arr(q) << ",\"T_colmajor\":" << arr(flat) << "," << metrics_json(m) << "}";
      first = false;
    }
    out << "]}";
    return out.str();
  }

  // ---------- transitions ----------
  bool plan_path(const std::string& planner, const Vec& a, const Vec& b, robot_trajectory::RobotTrajectoryPtr& traj, std::string& why) {
    planning_interface::MotionPlanRequest r;
    r.group_name = group_->getName();
    State start(model_); start.setToDefaultValues(); start.setJointGroupPositions(group_, a); start.update();
    moveit::core::robotStateToRobotStateMsg(start, r.start_state);
    State goal(model_); goal.setToDefaultValues(); goal.setJointGroupPositions(group_, b); goal.update();
    r.goal_constraints.push_back(kinematic_constraints::constructGoalConstraints(goal, group_, 1e-4, 1e-4));
    r.max_velocity_scaling_factor = req_["velocity_scaling"].as<double>(0.5);
    r.max_acceleration_scaling_factor = req_["acceleration_scaling"].as<double>(0.5);
    std::shared_ptr<planning_pipeline::PlanningPipeline> pipe;
    if (planner == "pilz_ptp") { pipe = pilz(); r.pipeline_id = "pilz"; r.planner_id = "PTP"; r.allowed_planning_time = 5.0; }
    else if (planner == "ompl_rrtconnect") {
      pipe = ompl(); r.pipeline_id = "ompl"; r.planner_id = "RRTConnectkConfigDefault";
      r.allowed_planning_time = req_["ompl_time_s"].as<double>(2.0); r.num_planning_attempts = req_["ompl_attempts"].as<int>(3);
    } else { why = "unknown planner " + planner; return false; }
    planning_interface::MotionPlanResponse res;
    if (!pipe->generatePlan(scene_, r, res) || res.error_code.val != moveit_msgs::msg::MoveItErrorCodes::SUCCESS || !res.trajectory) {
      why = planner + ": planning failed (MoveIt error " + std::to_string(res.error_code.val) + ")";
      if (planner == "pilz_ptp") {  // diagnose the rejected PTP (straight joint-space) path with the same dense checks
        robot_trajectory::RobotTrajectory line(model_, group_);
        line.addSuffixWayPoint(start, 0.0); line.addSuffixWayPoint(goal, 1.0);
        std::ostringstream ignore; std::string diag;
        if (!validate(line, ignore, diag, false)) why += "; PTP path check: " + diag;
      }
      return false;
    }
    traj = res.trajectory; return true;
  }

  std::shared_ptr<planning_pipeline::PlanningPipeline> pilz() {
    if (!pilz_) pilz_ = std::make_shared<planning_pipeline::PlanningPipeline>(model_, node_, "pilz");
    return pilz_;
  }
  std::shared_ptr<planning_pipeline::PlanningPipeline> ompl() {
    if (!ompl_) ompl_ = std::make_shared<planning_pipeline::PlanningPipeline>(model_, node_, "ompl");
    return ompl_;
  }

  // Re-time the geometric path with explicit (assumed) limits, then validate densely.
  bool retime(robot_trajectory::RobotTrajectory& traj, std::string& why) {
    std::unordered_map<std::string, double> vmax, amax;
    for (const auto& j : req_["limits"]) {
      vmax[j.first.as<std::string>()] = j.second["max_velocity"].as<double>();
      amax[j.first.as<std::string>()] = j.second["max_acceleration"].as<double>();
    }
    const double vs = req_["velocity_scaling"].as<double>(0.5), as = req_["acceleration_scaling"].as<double>(0.5);
    // Rebuild a pure geometric path (drop the planner's own timing) before TOTG.
    robot_trajectory::RobotTrajectory path(model_, group_);
    for (size_t i = 0; i < traj.getWayPointCount(); ++i) path.addSuffixWayPoint(traj.getWayPoint(i), 0.0);
    trajectory_processing::TimeOptimalTrajectoryGeneration totg(0.01, req_["resample_dt_s"].as<double>(0.02));
    if (!totg.computeTimeStamps(path, vmax, amax, vs, as)) { why = "TOTG failed"; return false; }
    if (req_["time_parameterization"].as<std::string>("totg") == "ruckig") {
      if (!trajectory_processing::RuckigSmoothing::applySmoothing(path, vs, as)) { why = "Ruckig smoothing failed"; return false; }
    }
    // Rest-to-rest segment: TOTG's resampled endpoints carry a small numerical velocity residual; record it, then
    // set the endpoints exactly at rest (stop-and-capture requires v = 0 at capture poses).
    endpoint_residual_ = 0.0;
    for (size_t i : {size_t(0), path.getWayPointCount() - 1}) {
      auto& w = path.getWayPointPtr(i);
      for (const auto& n : group_->getVariableNames()) {
        if (w->hasVelocities()) { endpoint_residual_ = std::max(endpoint_residual_, std::abs(w->getVariableVelocity(n))); w->setVariableVelocity(n, 0.0); }
        if (w->hasAccelerations()) w->setVariableAcceleration(n, 0.0);
      }
    }
    traj = path; return true;
  }
  double endpoint_residual_ = 0.0;

  bool validate(const robot_trajectory::RobotTrajectory& traj, std::ostringstream& stats, std::string& why, bool timed = true) {
    const double step = req_["max_joint_step_rad"].as<double>(0.01);
    const double sig_rej = req_["sigma_reject"].as<double>(0.02), clr_rej = req_["clearance_reject_m"].as<double>(0.005);
    std::unordered_map<std::string, double> vmax, amax;
    for (const auto& j : req_["limits"]) {
      vmax[j.first.as<std::string>()] = j.second["max_velocity"].as<double>();
      amax[j.first.as<std::string>()] = j.second["max_acceleration"].as<double>();
    }
    const double vs = req_["velocity_scaling"].as<double>(0.5), as = req_["acceleration_scaling"].as<double>(0.5);
    double min_sigma = 1e9, min_clear = 1e9, min_self = 1e9, max_vratio = 0, max_aratio = 0; int samples = 0;
    State st(model_);
    const auto& vars = group_->getVariableNames();
    for (size_t i = 0; i < traj.getWayPointCount(); ++i) {
      const State& w = traj.getWayPoint(i);
      for (size_t j = 0; j < vars.size(); ++j) {
        max_vratio = std::max(max_vratio, std::abs(w.getVariableVelocity(vars[j])) / (vmax[vars[j]] * vs));
        if (w.hasAccelerations()) max_aratio = std::max(max_aratio, std::abs(w.getVariableAcceleration(vars[j])) / (amax[vars[j]] * as));
      }
      if (i == 0) continue;
      Vec qa, qb; traj.getWayPoint(i - 1).copyJointGroupPositions(group_, qa); w.copyJointGroupPositions(group_, qb);
      double d = 0; for (size_t j = 0; j < qa.size(); ++j) d = std::max(d, std::abs(qb[j] - qa[j]));
      int n = std::max(1, int(std::ceil(d / step)));
      for (int k = (i == 1 ? 0 : 1); k <= n; ++k) {
        double s = double(k) / n; Vec q(qa.size());
        for (size_t j = 0; j < q.size(); ++j) q[j] = (1 - s) * qa[j] + s * qb[j];
        st.setToDefaultValues(); st.setJointGroupPositions(group_, q);
        Metrics m = metrics(st); ++samples;
        min_sigma = std::min(min_sigma, m.sigma); min_clear = std::min(min_clear, m.clearance); min_self = std::min(min_self, m.self_clearance);
        std::string at = " at waypoint " + std::to_string(i) + " s=" + num(s);
        if (!m.bounds) { why = "joint bounds" + at; }
        else if (m.collision) { why = "collision " + m.contact + at; }
        else if (std::min(m.clearance, m.self_clearance) < clr_rej) {
          why = "insufficient_clearance world=" + num(m.clearance) + " self=" + num(m.self_clearance) + " m" + at; }
        else if (m.sigma < sig_rej) { why = "near_singularity sigma=" + num(m.sigma) + at; }
        if (!why.empty()) break;
      }
      if (!why.empty()) break;
    }
    // TOTG resampling may overshoot limits by numerical noise only; allow 2 %.
    if (!timed) return why.empty();
    if (why.empty() && max_vratio > 1.02) why = "velocity limit ratio " + num(max_vratio);
    if (why.empty() && max_aratio > 1.02) why = "acceleration limit ratio " + num(max_aratio);
    stats << "\"validation_samples\":" << samples << ",\"min_sigma_scaled\":" << num(min_sigma) << ",\"min_clearance_m\":" << num(min_clear) << ",\"min_self_clearance_m\":" << num(min_self)
          << ",\"max_velocity_ratio\":" << num(max_vratio) << ",\"max_acceleration_ratio\":" << num(max_aratio);
    return why.empty();
  }

  std::string transitions() {
    std::vector<std::string> planners;
    for (const auto& p : req_["planners"]) planners.push_back(p.as<std::string>());
    std::ostringstream out; out << "{\"mode\":\"transitions\",\"segments\":[";
    bool first = true;
    for (const auto& seg : req_["segments"]) {
      Vec a = vec(seg["start"]), b = vec(seg["goal"]);
      std::string attempts = "[", chosen; robot_trajectory::RobotTrajectoryPtr best; std::string best_stats; double best_residual = 0;
      auto t0 = std::chrono::steady_clock::now();
      for (size_t pi = 0; pi < planners.size() && !best; ++pi) {
        robot_trajectory::RobotTrajectoryPtr traj; std::string why;
        bool ok = plan_path(planners[pi], a, b, traj, why) && retime(*traj, why);
        std::ostringstream stats;
        if (ok) ok = validate(*traj, stats, why);
        attempts += std::string(attempts.size() > 1 ? "," : "") + "{\"planner\":\"" + planners[pi] + "\",\"ok\":" + (ok ? "true" : "false") +
                    ",\"reason\":\"" + esc(why) + "\"" + (stats.str().empty() ? "" : "," + stats.str()) + "}";
        if (ok) { best = traj; chosen = planners[pi]; best_stats = stats.str(); best_residual = endpoint_residual_; }
      }
      double ms = std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
      out << (first ? "" : ",") << "{\"id\":\"" << esc(seg["id"].as<std::string>()) << "\",\"ok\":" << (best ? "true" : "false")
          << ",\"planner\":\"" << chosen << "\",\"planning_ms\":" << num(ms) << ",\"attempts\":" << attempts << "]";
      first = false;
      if (best) {
        out << "," << best_stats << ",\"totg_endpoint_velocity_residual_rad_s\":" << num(best_residual)
            << ",\"duration_s\":" << num(best->getDuration()) << ",\"points\":[";
        double t = 0;
        for (size_t i = 0; i < best->getWayPointCount(); ++i) {
          t += best->getWayPointDurationFromPrevious(i);
          const State& w = best->getWayPoint(i);
          Vec q, v, acc; w.copyJointGroupPositions(group_, q);
          for (const auto& n : group_->getVariableNames()) {
            v.push_back(w.hasVelocities() ? w.getVariableVelocity(n) : 0.0);
            acc.push_back(w.hasAccelerations() ? w.getVariableAcceleration(n) : 0.0);
          }
          out << (i ? "," : "") << "{\"t\":" << num(t) << ",\"q\":" << arr(q) << ",\"dq\":" << arr(v) << ",\"ddq\":" << arr(acc) << "}";
        }
        out << "]";
      }
      out << "}";
    }
    out << "]}";
    return out.str();
  }

private:
  rclcpp::Node::SharedPtr node_; YAML::Node req_;
  std::shared_ptr<robot_model_loader::RobotModelLoader> loader_;
  moveit::core::RobotModelPtr model_;
  const moveit::core::JointModelGroup* group_ = nullptr;
  const moveit::core::LinkModel* tip_ = nullptr;
  planning_scene::PlanningScenePtr scene_;
  std::shared_ptr<planning_pipeline::PlanningPipeline> pilz_, ompl_;
  double L_ = 1.5;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("abb_camera_moveit_tool",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true));
  int code = 0;
  try {
    const auto req_path = node->get_parameter("request").as_string();
    const auto res_path = node->get_parameter("response").as_string();
    YAML::Node req = YAML::LoadFile(req_path);
    Tool tool(node, req);
    const auto mode = req["mode"].as<std::string>();
    std::string result = mode == "evaluate" ? tool.evaluate() : mode == "transitions" ? tool.transitions()
                                            : throw std::runtime_error("unknown mode " + mode);
    std::ofstream(res_path) << result;
    std::cout << "camera_moveit_tool: " << mode << " done -> " << res_path << std::endl;
  } catch (const std::exception& e) {
    std::cerr << "camera_moveit_tool FAILED: " << e.what() << std::endl; code = 1;
  }
  rclcpp::shutdown();
  return code;
}
