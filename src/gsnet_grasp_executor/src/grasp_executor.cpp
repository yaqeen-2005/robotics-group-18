// Pick with MoveIt 2 using grasps from gsnet_grasp's ~/detect_grasps service.
//
//   ~/pick (std_srvs/Trigger): detect -> for each grasp (best first):
//       plan to pre-grasp (back off along the approach axis) -> straight-line
//       approach -> close gripper -> lift -> home.
//
// Grasp poses are tool (TCP) poses with +Z = approach, +Y = finger closing,
// `ee_link` must have the same axis convention; `tcp_offset` is the distance
// from ee_link to the TCP along its +Z (Panda: panda_hand -> fingertip centre
// = 0.1034 m; use 0 if ee_link already is the TCP).
#include <chrono>
#include <memory>
#include <string>
#include <thread>

#include <Eigen/Geometry>
#include <moveit/move_group_interface/move_group_interface.h>
#include <rclcpp/rclcpp.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_eigen/tf2_eigen.hpp>

#include "gsnet_grasp_interfaces/srv/detect_grasps.hpp"

using DetectGrasps = gsnet_grasp_interfaces::srv::DetectGrasps;
using Trigger = std_srvs::srv::Trigger;
using MGI = moveit::planning_interface::MoveGroupInterface;
using namespace std::chrono_literals;

class GraspExecutor
{
public:
  explicit GraspExecutor(const rclcpp::Node::SharedPtr & node) : node_(node)
  {
    auto P = [&](const std::string & n, auto v) { return node_->declare_parameter(n, v); };
    arm_group_ = P("arm_group", std::string("panda_arm"));
    gripper_group_ = P("gripper_group", std::string("hand"));
    ee_link_ = P("ee_link", std::string("panda_hand"));
    tcp_offset_ = P("tcp_offset", 0.1034);
    detect_service_ = P("detect_service", std::string("/grasp_detector/detect_grasps"));
    open_state_ = P("gripper_open_state", std::string("open"));
    close_state_ = P("gripper_close_state", std::string("close"));
    home_state_ = P("home_state", std::string("ready"));
    pre_grasp_distance_ = P("pre_grasp_distance", 0.10);
    lift_distance_ = P("lift_distance", 0.10);
    gripper_max_width_ = P("gripper_max_width", 0.08);
    min_cartesian_fraction_ = P("min_cartesian_fraction", 0.9);
    max_grasps_to_try_ = P("max_grasps_to_try", 10);
    velocity_scaling_ = P("velocity_scaling", 0.3);
    acceleration_scaling_ = P("acceleration_scaling", 0.3);
    planning_time_ = P("planning_time", 5.0);
    execute_ = P("execute", true);

    cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    client_cb_group_ = node_->create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    detect_client_ = node_->create_client<DetectGrasps>(
      detect_service_, rclcpp::ServicesQoS(), client_cb_group_);
    pick_srv_ = node_->create_service<Trigger>(
      "~/pick",
      [this](const Trigger::Request::SharedPtr, Trigger::Response::SharedPtr res) {
        std::string msg;
        res->success = pick(msg);
        res->message = msg;
        if (res->success) {
          RCLCPP_INFO(node_->get_logger(), "pick: %s", msg.c_str());
        } else {
          RCLCPP_WARN(node_->get_logger(), "pick: %s", msg.c_str());
        }
      },
      rclcpp::ServicesQoS(), cb_group_);
  }

  void init_moveit()
  {
    arm_ = std::make_shared<MGI>(node_, arm_group_);
    gripper_ = std::make_shared<MGI>(node_, gripper_group_);
    arm_->setEndEffectorLink(ee_link_);
    arm_->setPlanningTime(planning_time_);
    arm_->setMaxVelocityScalingFactor(velocity_scaling_);
    arm_->setMaxAccelerationScalingFactor(acceleration_scaling_);
    gripper_->setMaxVelocityScalingFactor(1.0);
    RCLCPP_INFO(node_->get_logger(), "grasp_executor ready: arm=%s ee=%s frame=%s, call ~/pick",
                arm_group_.c_str(), ee_link_.c_str(), arm_->getPlanningFrame().c_str());
  }

private:
  bool run(MGI & g, const char * what)
  {
    MGI::Plan plan;
    if (g.plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_WARN(node_->get_logger(), "planning failed: %s", what);
      return false;
    }
    if (!execute_) return true;
    if (g.execute(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      RCLCPP_WARN(node_->get_logger(), "execution failed: %s", what);
      return false;
    }
    return true;
  }

  bool named(MGI & g, const std::string & state)
  {
    if (state.empty()) return true;
    g.setNamedTarget(state);
    return run(g, state.c_str());
  }

  // straight line from the current pose to `target`
  bool cartesian(const geometry_msgs::msg::Pose & target, const char * what)
  {
    moveit_msgs::msg::RobotTrajectory traj;
    double fraction = arm_->computeCartesianPath({target}, 0.005, traj);
    if (fraction < min_cartesian_fraction_) {
      RCLCPP_WARN(node_->get_logger(), "%s: only %.0f%% of the straight line is feasible",
                  what, 100.0 * fraction);
      return false;
    }
    if (!execute_) return true;
    return arm_->execute(traj) == moveit::core::MoveItErrorCode::SUCCESS;
  }

  bool pick(std::string & msg)
  {
    if (!arm_) { msg = "MoveIt not initialised"; return false; }
    if (!detect_client_->wait_for_service(3s)) {
      msg = "detection service " + detect_service_ + " not available";
      return false;
    }
    auto req = std::make_shared<DetectGrasps::Request>();
    req->max_grasps = max_grasps_to_try_;
    auto fut = detect_client_->async_send_request(req);
    if (fut.wait_for(60s) != std::future_status::ready) { msg = "detection timed out"; return false; }
    auto res = fut.get();
    if (!res->success || res->grasps.empty()) { msg = "no grasps: " + res->message; return false; }
    RCLCPP_INFO(node_->get_logger(), "detector: %s", res->message.c_str());

    const std::string frame = arm_->getPlanningFrame();
    if (!named(*gripper_, open_state_)) { msg = "could not open gripper"; return false; }

    int idx = 0, n_wide = 0, n_frame = 0;
    for (const auto & g : res->grasps) {
      ++idx;
      if (g.pose.header.frame_id != frame) {
        RCLCPP_WARN(node_->get_logger(), "grasp %d in '%s' but planning frame is '%s'; set the "
                    "detector's target_frame to '%s'", idx, g.pose.header.frame_id.c_str(),
                    frame.c_str(), frame.c_str());
        ++n_frame;
        continue;
      }
      if (g.width > gripper_max_width_) {
        RCLCPP_INFO(node_->get_logger(), "grasp %d: width %.3f > gripper max %.3f, skip",
                    idx, g.width, gripper_max_width_);
        ++n_wide;
        continue;
      }
      Eigen::Isometry3d T;
      tf2::fromMsg(g.pose.pose, T);
      T = T * Eigen::Translation3d(0, 0, -tcp_offset_);  // TCP pose -> ee_link pose
      const Eigen::Isometry3d pre = T * Eigen::Translation3d(0, 0, -pre_grasp_distance_);
      Eigen::Isometry3d lift = T;
      lift.translation().z() += lift_distance_;

      arm_->setStartStateToCurrentState();
      geometry_msgs::msg::PoseStamped pre_msg;
      pre_msg.header.frame_id = frame;
      pre_msg.pose = tf2::toMsg(pre);
      arm_->setPoseTarget(pre_msg, ee_link_);
      if (!run(*arm_, "pre-grasp")) continue;  // unreachable: try the next grasp
      RCLCPP_INFO(node_->get_logger(), "grasp %d (score %.3f): at pre-grasp", idx, g.score);

      if (!cartesian(tf2::toMsg(T), "approach")) {
        named(*arm_, home_state_);
        continue;
      }
      if (!named(*gripper_, close_state_)) { msg = "could not close gripper"; return false; }
      if (!cartesian(tf2::toMsg(lift), "lift"))
        RCLCPP_WARN(node_->get_logger(), "lift failed, going home anyway");
      named(*arm_, home_state_);
      msg = "picked with grasp " + std::to_string(idx) + "/" + std::to_string(res->grasps.size()) +
            " (score " + std::to_string(g.score) + ")" + (execute_ ? "" : " [plan only]");
      return true;
    }
    named(*arm_, home_state_);
    msg = "no usable grasp among " + std::to_string(res->grasps.size()) + ": " +
          std::to_string(n_wide) + " too wide for the gripper, " + std::to_string(n_frame) +
          " in the wrong frame, " + std::to_string(res->grasps.size() - n_wide - n_frame) +
          " unreachable / not plannable";
    return false;
  }

  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<MGI> arm_, gripper_;
  rclcpp::CallbackGroup::SharedPtr cb_group_, client_cb_group_;
  rclcpp::Client<DetectGrasps>::SharedPtr detect_client_;
  rclcpp::Service<Trigger>::SharedPtr pick_srv_;
  std::string arm_group_, gripper_group_, ee_link_, detect_service_, open_state_, close_state_, home_state_;
  double tcp_offset_, pre_grasp_distance_, lift_distance_, gripper_max_width_, min_cartesian_fraction_;
  double velocity_scaling_, acceleration_scaling_, planning_time_;
  int64_t max_grasps_to_try_;
  bool execute_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>(
    "grasp_executor", rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(false));
  rclcpp::executors::MultiThreadedExecutor exec(rclcpp::ExecutorOptions(), 4);
  exec.add_node(node);
  std::thread spinner([&exec]() { exec.spin(); });
  GraspExecutor ge(node);
  ge.init_moveit();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
