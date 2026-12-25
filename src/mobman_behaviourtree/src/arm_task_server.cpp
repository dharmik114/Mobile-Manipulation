// Your pick_and_hold.cpp + move_and_place.cpp as ONE node that waits for goals.
// Action: /arm_task   task = "pick" | "place" | "hold"
#include <atomic>
#include <chrono>
#include <map>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <moveit/move_group_interface/move_group_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "mobman_behaviourtree/action/arm_task.hpp"

using moveit::planning_interface::MoveGroupInterface;
using ArmTask = mobman_behaviourtree::action::ArmTask;
using GoalHandle = rclcpp_action::ServerGoalHandle<ArmTask>;

class ArmTaskServer : public rclcpp::Node
{
public:
  ArmTaskServer()
  : Node("arm_task_server",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)) {}

  void init()   // call after the executor is spinning
  {
    gripper_open_ = param<double>("gripper_open", 0.009);
    // The URDF limits both gripper joints to [-0.010, 0.019].
    gripper_closed_ = param<double>("gripper_closed", -0.010);
    place_xyz_ = param<std::vector<double>>("place_xyz", {0.246, 0.0, 0.010});
    hold_ = param<std::vector<double>>("hold_joints", {0.0, -1.48353, 1.309, 0.698132});
    settle_ms_ = param<int>("settle_ms", 1000);
    grasp_min_ = param<double>("grasp_min_position", -1.0);

    arm_ = std::make_shared<MoveGroupInterface>(shared_from_this(), "arm");
    arm_->setPoseReferenceFrame("base_footprint");
    arm_->setEndEffectorLink("end_effector_link");
    arm_->setPlanningTime(param<double>("planning_time", 5.0));
    gripper_ = std::make_shared<MoveGroupInterface>(shared_from_this(), "gripper");

    server_ = rclcpp_action::create_server<ArmTask>(
      this, "arm_task",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const ArmTask::Goal> g) {
        if (g->task == "pick" || g->task == "place" || g->task == "hold")
          return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
        RCLCPP_ERROR(get_logger(), "Unknown task '%s'", g->task.c_str());
        return rclcpp_action::GoalResponse::REJECT;
      },
      [this](std::shared_ptr<GoalHandle>) {   // cancel / E-stop: stop the arm now
        cancel_ = true;
        arm_->stop();
        gripper_->stop();
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<GoalHandle> gh) { std::thread([this, gh]() { execute(gh); }).detach(); });
    RCLCPP_INFO(get_logger(), "arm_task server ready.");
  }

private:
  template<typename T>
  T param(const std::string & n, const T & def)
  {
    if (!has_parameter(n)) declare_parameter<T>(n, def);
    return get_parameter(n).get_value<T>();
  }

  void feedback(const std::shared_ptr<GoalHandle> & gh, const std::string & s)
  {
    auto fb = std::make_shared<ArmTask::Feedback>();
    fb->status = s;
    gh->publish_feedback(fb);
    RCLCPP_INFO(get_logger(), "%s", s.c_str());
  }

  bool moveStep(const std::shared_ptr<MoveGroupInterface> & g, const std::string & name)
  {
    if (cancel_) { err_ = "cancelled"; return false; }
    g->setStartStateToCurrentState();
    MoveGroupInterface::Plan plan;
    if (g->plan(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      err_ = "[" + name + "] planning failed"; RCLCPP_ERROR(get_logger(), "%s", err_.c_str()); return false;
    }
    if (cancel_) { err_ = "cancelled"; return false; }
    if (g->execute(plan) != moveit::core::MoveItErrorCode::SUCCESS) {
      err_ = "[" + name + "] execution failed"; RCLCPP_ERROR(get_logger(), "%s", err_.c_str()); return false;
    }
    return true;
  }

  bool moveArmPosition(double x, double y, double z, const std::string & name)
  {
    RCLCPP_INFO(get_logger(), "[%s] end_effector target in base_footprint: x=%.3f y=%.3f z=%.3f",
      name.c_str(), x, y, z);
    arm_->setStartStateToCurrentState();
    if (!arm_->setPositionTarget(x, y, z, "end_effector_link")) { err_ = "could not set position target"; return false; }
    return moveStep(arm_, name);
  }

  bool moveGripper(double pos, const std::string & name)
  {
    gripper_->setStartStateToCurrentState();
    const std::map<std::string, double> t{{"gripper_left_joint", pos}, {"gripper_right_joint", pos}};
    if (!gripper_->setJointValueTarget(t)) { err_ = "could not set gripper target"; return false; }
    return moveStep(gripper_, name);
  }

  bool moveArmHold()
  {
    if (hold_.size() != 4) { err_ = "hold_joints needs 4 values"; return false; }
    const std::map<std::string, double> t{
      {"joint1", hold_[0]}, {"joint2", hold_[1]}, {"joint3", hold_[2]}, {"joint4", hold_[3]}};
    arm_->setStartStateToCurrentState();
    if (!arm_->setJointValueTarget(t)) { err_ = "could not set hold target"; return false; }
    return moveStep(arm_, "hold pose");
  }

  void settle() { std::this_thread::sleep_for(std::chrono::milliseconds(settle_ms_)); }

  bool doPick(const std::shared_ptr<GoalHandle> & gh, double x, double y, double z)
  {
    feedback(gh, "Opening gripper");
    if (!moveGripper(gripper_open_, "open gripper")) return false;
    feedback(gh, "Moving to pick position");
    if (!moveArmPosition(x, y, z, "pick position")) return false;
    feedback(gh, "Closing gripper");
    if (!moveGripper(gripper_closed_, "close gripper")) return false;
    settle();
    if (grasp_min_ > -0.999) {   // enabled only if grasp_min_position > -1.0
      const auto v = gripper_->getCurrentJointValues();
      if (!v.empty() && v[0] < grasp_min_) {
        err_ = "grasp failed: gripper closed completely (cube missed)";
        RCLCPP_ERROR(get_logger(), "%s", err_.c_str());
        return false;
      }
    }
    feedback(gh, "Going to hold pose");
    return moveArmHold();
  }

  bool doPlace(const std::shared_ptr<GoalHandle> & gh, double x, double y, double z)
  {
    feedback(gh, "Moving to place position");
    if (!moveArmPosition(x, y, z, "place position")) return false;
    feedback(gh, "Opening gripper");
    if (!moveGripper(gripper_open_, "open gripper")) return false;
    settle();
    feedback(gh, "Going to hold pose");
    return moveArmHold();
  }

  void execute(std::shared_ptr<GoalHandle> gh)
  {
    std::lock_guard<std::mutex> lock(exec_m_);   // one arm task at a time
    cancel_ = gh->is_canceling();
    err_.clear();
    const auto goal = gh->get_goal();
    auto result = std::make_shared<ArmTask::Result>();
    bool ok = false;
    if (!arm_->getCurrentState(5.0)) {
      err_ = "No current robot state (/joint_states, use_sim_time?)";
    } else if (goal->task == "pick") {
      ok = doPick(gh, goal->x, goal->y, goal->z);
    } else if (goal->task == "place") {
      const bool use_goal = goal->x > 0.0;
      ok = doPlace(gh, use_goal ? goal->x : place_xyz_[0], use_goal ? goal->y : place_xyz_[1],
          use_goal ? goal->z : place_xyz_[2]);
    } else {
      feedback(gh, "Going to hold pose");
      ok = moveArmHold();
    }
    if (gh->is_canceling()) {
      result->success = false; result->message = "cancelled"; gh->canceled(result); return;
    }
    result->success = ok;
    result->message = ok ? "done" : err_;
    if (ok) gh->succeed(result); else gh->abort(result);
  }

  std::shared_ptr<MoveGroupInterface> arm_, gripper_;
  rclcpp_action::Server<ArmTask>::SharedPtr server_;
  std::mutex exec_m_;
  std::atomic_bool cancel_{false};
  std::string err_;
  double gripper_open_{0.009}, gripper_closed_{-0.010}, grasp_min_{-1.0};
  std::vector<double> place_xyz_, hold_;
  int settle_ms_{1000};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ArmTaskServer>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });
  node->init();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
