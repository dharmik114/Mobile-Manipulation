// BT leaf nodes. Each one calls an existing action server / topic.
#pragma once
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <map>
#include <memory>
#include <mutex>
#include <string>

#include <behaviortree_cpp/bt_factory.h>
#include <geometry_msgs/msg/point_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav2_msgs/action/navigate_to_pose.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>

#include "mobman_behaviourtree/action/arm_task.hpp"

namespace mobman_bt
{

struct Context
{
  rclcpp::Node::SharedPtr node;
  std::map<std::string, std::array<double, 3>> poses;   // name -> x, y, yaw (map frame)
  std::atomic_bool estop{false};                        // true = everything paused
  bool use_camera{true};
  std::array<double, 3> fixed_pick{0.246, 0.0, 0.0125};
  std::string cube_topic_prefix{"/cube_position/"};
  double camera_timeout{6.0};
  double pick_z{0.0125};
  double pick_z_offset{0.06};
  double align_target_x{0.246}, align_tol_x{0.01}, align_tol_y{0.01}, align_timeout{40.0};
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub;

  void setStep(const std::string & s) { std::lock_guard<std::mutex> l(m_); step_ = s; }
  std::string getStep() { std::lock_guard<std::mutex> l(m_); return step_; }
private:
  std::mutex m_;
  std::string step_;
};
using ContextPtr = std::shared_ptr<Context>;

// Generic "call an action server and wait". Cancels on halt, pauses on E-stop
// (cancels the goal, re-sends it when the E-stop is released).
template<typename ActionT>
class RosActionBT : public BT::StatefulActionNode
{
public:
  using Client = rclcpp_action::Client<ActionT>;
  using GoalHandle = rclcpp_action::ClientGoalHandle<ActionT>;

  RosActionBT(const std::string & name, const BT::NodeConfig & cfg, ContextPtr ctx,
    const std::string & action_name)
  : BT::StatefulActionNode(name, cfg), ctx_(std::move(ctx))
  {
    client_ = rclcpp_action::create_client<ActionT>(ctx_->node, action_name);
  }
  ~RosActionBT() override { cancelCurrent(); }

  BT::NodeStatus onStart() override
  {
    ctx_->setStep(name());
    paused_ = false;
    if (ctx_->estop) { paused_ = true; return BT::NodeStatus::RUNNING; }
    return send() ? BT::NodeStatus::RUNNING : BT::NodeStatus::FAILURE;
  }

  BT::NodeStatus onRunning() override
  {
    {
      std::lock_guard<std::mutex> l(m_);
      if (state_ == State::SUCCEEDED) return BT::NodeStatus::SUCCESS;
      if (state_ == State::FAILED) return BT::NodeStatus::FAILURE;
    }
    if (ctx_->estop) {
      if (!paused_) { paused_ = true; cancelCurrent(); }
      return BT::NodeStatus::RUNNING;
    }
    if (paused_) {
      paused_ = false;
      return send() ? BT::NodeStatus::RUNNING : BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override { cancelCurrent(); }

protected:
  virtual bool fillGoal(typename ActionT::Goal & goal) = 0;

  bool send()
  {
    typename ActionT::Goal goal;
    if (!fillGoal(goal)) return false;
    if (!client_->wait_for_action_server(std::chrono::seconds(2))) {
      RCLCPP_ERROR(ctx_->node->get_logger(), "[%s] action server not available", name().c_str());
      return false;
    }
    int gen;
    {
      std::lock_guard<std::mutex> l(m_);
      gen = ++gen_; state_ = State::PENDING; gh_.reset();
    }
    typename Client::SendGoalOptions opts;
    opts.goal_response_callback = [this, gen](typename GoalHandle::SharedPtr gh) {
      std::lock_guard<std::mutex> l(m_);
        if (gen != gen_) {
          if (gh) {
            try { client_->async_cancel_goal(gh); }
            catch (const std::exception & e) {
              RCLCPP_DEBUG(ctx_->node->get_logger(), "[%s] stale goal was already finished: %s",
                name().c_str(), e.what());
            }
          }
          return;
        }
        if (!gh) {
          state_ = State::FAILED;
          RCLCPP_ERROR(ctx_->node->get_logger(), "[%s] action goal rejected", name().c_str());
        } else {
          gh_ = gh;
        }
      };
    opts.result_callback = [this, gen](const typename GoalHandle::WrappedResult & r) {
        std::lock_guard<std::mutex> l(m_);
        if (gen != gen_) return;
        state_ = (r.code == rclcpp_action::ResultCode::SUCCEEDED) ? State::SUCCEEDED : State::FAILED;
        // The goal is no longer cancellable after Nav2 has reported a result.
        // Clear the handle so tree.haltTree() does not try to cancel a finished
        // goal and throw UnknownGoalHandleError during normal completion.
        gh_.reset();
        if (r.code != rclcpp_action::ResultCode::SUCCEEDED) {
          RCLCPP_ERROR(ctx_->node->get_logger(), "[%s] action failed with result code %d",
            name().c_str(), static_cast<int>(r.code));
        }
      };
    client_->async_send_goal(goal, opts);
    return true;
  }

  void cancelCurrent()
  {
    typename GoalHandle::SharedPtr gh;
    State previous_state;
    {
      std::lock_guard<std::mutex> l(m_);
      ++gen_;
      gh = gh_;
      previous_state = state_;
      gh_.reset();
      state_ = State::IDLE;
    }
    if (gh && previous_state != State::SUCCEEDED && previous_state != State::FAILED) {
      // Do not start the recovery tree while Nav2 is still processing the
      // previous goal cancellation.  Otherwise the return-home goal can race
      // the old goal and the robot appears to stop instead of recovering.
      try {
        auto cancel_future = client_->async_cancel_goal(gh);
        cancel_future.wait_for(std::chrono::milliseconds(750));
      } catch (const std::exception & e) {
        // A result and a halt can legitimately race.  In that case Nav2 may
        // already have removed the goal; there is nothing left to cancel.
        RCLCPP_DEBUG(ctx_->node->get_logger(), "[%s] goal was already finished: %s",
          name().c_str(), e.what());
      }
    }
  }

  enum class State { IDLE, PENDING, SUCCEEDED, FAILED };
  ContextPtr ctx_;
  typename Client::SharedPtr client_;
  typename GoalHandle::SharedPtr gh_;
  std::mutex m_;
  State state_{State::IDLE};
  int gen_{0};
  bool paused_{false};
};

// ---------------- Nav2 NavigateToPose ----------------
using NavAction = nav2_msgs::action::NavigateToPose;

class NavigateTo : public RosActionBT<NavAction>
{
public:
  NavigateTo(const std::string & n, const BT::NodeConfig & c, ContextPtr ctx)
  : RosActionBT<NavAction>(n, c, ctx, actionName(ctx)) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("location", "pose name: pick_<color> | base | home")};
  }

protected:
  static std::string actionName(const ContextPtr & ctx)
  {
    const std::string ns = ctx->node->get_namespace();   // convert to std::string first
    if (ns.empty() || ns == "/") return "/navigate_to_pose";
    return ns + "/navigate_to_pose";
  }

  bool fillGoal(NavAction::Goal & goal) override
  {
    std::string loc;
    if (!getInput("location", loc)) { RCLCPP_ERROR(ctx_->node->get_logger(), "NavigateTo: no location"); return false; }
    auto it = ctx_->poses.find(loc);
    if (it == ctx_->poses.end()) { RCLCPP_ERROR(ctx_->node->get_logger(), "unknown pose '%s'", loc.c_str()); return false; }
    const auto & p = it->second;
    RCLCPP_INFO(ctx_->node->get_logger(), "[%s] goal map=(%.3f, %.3f), yaw=%.3f",
      name().c_str(), p[0], p[1], p[2]);
    goal.pose.header.frame_id = "map";
    goal.pose.header.stamp = ctx_->node->now();
    goal.pose.pose.position.x = p[0];
    goal.pose.pose.position.y = p[1];
    goal.pose.pose.orientation.z = std::sin(p[2] / 2.0);
    goal.pose.pose.orientation.w = std::cos(p[2] / 2.0);
    return true;
  }
};

// ---------------- Arm: pick / place / hold ----------------
using ArmAction = mobman_behaviourtree::action::ArmTask;

class ArmTaskNode : public RosActionBT<ArmAction>
{
public:
  ArmTaskNode(const std::string & n, const BT::NodeConfig & c, ContextPtr ctx)
  : RosActionBT<ArmAction>(n, c, ctx, actionName(ctx)) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("task", "pick | place | hold"),
      BT::InputPort<double>("x", 0.0, "target x (base_footprint)"),
      BT::InputPort<double>("y", 0.0, "target y"), BT::InputPort<double>("z", 0.0, "target z")};
  }

protected:
  static std::string actionName(const ContextPtr & ctx)
  {
    const std::string ns = ctx->node->get_namespace();
    if (ns.empty() || ns == "/") return "/arm_task";
    return ns + "/arm_task";
  }

  bool fillGoal(ArmAction::Goal & goal) override
  {
    if (!getInput("task", goal.task)) return false;
    double x = 0, y = 0, z = 0;
    (void)getInput("x", x); (void)getInput("y", y); (void)getInput("z", z);
    goal.x = x; goal.y = y; goal.z = z;
    return true;
  }
};

// ---------------- Cube position from the detector ----------------
// Waits for a FRESH PointStamped on <cube_topic_prefix><color> (base_footprint frame).
class GetCubePosition : public BT::StatefulActionNode
{
public:
  GetCubePosition(const std::string & n, const BT::NodeConfig & c, ContextPtr ctx)
  : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts()
  {
    return {BT::InputPort<std::string>("color"),
      BT::OutputPort<double>("x"), BT::OutputPort<double>("y"), BT::OutputPort<double>("z")};
  }

  BT::NodeStatus onStart() override
  {
    ctx_->setStep(name());
    if (!ctx_->use_camera) {
      out(ctx_->fixed_pick[0], ctx_->fixed_pick[1], ctx_->fixed_pick[2]);
      return BT::NodeStatus::SUCCESS;
    }
    std::string color;
    if (!getInput("color", color)) return BT::NodeStatus::FAILURE;
    got_ = false;
    start_ = std::chrono::steady_clock::now();
    sub_ = ctx_->node->create_subscription<geometry_msgs::msg::PointStamped>(
      ctx_->cube_topic_prefix + color, 1,
      [this](geometry_msgs::msg::PointStamped::SharedPtr m) {
        std::lock_guard<std::mutex> l(m_); msg_ = *m; got_ = true;
      });
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    {
      std::lock_guard<std::mutex> l(m_);
      if (got_) {
        sub_.reset();
        // The detector reports the cube centre.  The arm target is the wrist
        // point, so keep the wrist above the cube instead of driving it into
        // the floor/collision geometry.
        const double detected_z = std::isfinite(msg_.point.z) ? msg_.point.z : ctx_->pick_z;
        out(msg_.point.x, msg_.point.y, detected_z + ctx_->pick_z_offset);
        return BT::NodeStatus::SUCCESS;
      }
    }
    const double dt = std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count();
    if (dt > ctx_->camera_timeout) {
      RCLCPP_ERROR(ctx_->node->get_logger(), "Cube not detected within %.1f s", ctx_->camera_timeout);
      sub_.reset();
      return BT::NodeStatus::FAILURE;
    }
    return BT::NodeStatus::RUNNING;
  }
  void onHalted() override { sub_.reset(); }

private:
  void out(double x, double y, double z) { (void)setOutput("x", x); (void)setOutput("y", y); (void)setOutput("z", z); }
  ContextPtr ctx_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_;
  std::mutex m_;
  geometry_msgs::msg::PointStamped msg_;
  bool got_{false};
  std::chrono::steady_clock::time_point start_;
};

// ---------------- Fine alignment (visual servoing) ----------------
// Drives slowly with /cmd_vel until the cube is at (align_target_x, 0) in base_footprint.
// Compensates the Nav2 stopping error so the arm's fixed reach works.
class AlignToCube : public BT::StatefulActionNode
{
public:
  AlignToCube(const std::string & n, const BT::NodeConfig & c, ContextPtr ctx)
  : BT::StatefulActionNode(n, c), ctx_(std::move(ctx)) {}

  static BT::PortsList providedPorts() { return {BT::InputPort<std::string>("color")}; }

  BT::NodeStatus onStart() override
  {
    ctx_->setStep(name());
    std::string color;
    if (!getInput("color", color)) return BT::NodeStatus::FAILURE;
    count_ = handled_ = ok_ = 0;
    lin_ = ang_ = 0.0;
    start_ = last_msg_ = std::chrono::steady_clock::now();
    sub_ = ctx_->node->create_subscription<geometry_msgs::msg::PointStamped>(
      ctx_->cube_topic_prefix + color, 1,
      [this](geometry_msgs::msg::PointStamped::SharedPtr m) {
        std::lock_guard<std::mutex> l(m_); msg_ = *m; ++count_;
      });
    return BT::NodeStatus::RUNNING;
  }

  BT::NodeStatus onRunning() override
  {
    const auto now = std::chrono::steady_clock::now();
    if (ctx_->estop) { drive(0, 0); start_ = last_msg_ = now; return BT::NodeStatus::RUNNING; }
    if (std::chrono::duration<double>(now - start_).count() > ctx_->align_timeout) {
      RCLCPP_ERROR(ctx_->node->get_logger(), "Alignment timed out");
      finish(); return BT::NodeStatus::FAILURE;
    }
    geometry_msgs::msg::Point p; bool fresh = false;
    {
      std::lock_guard<std::mutex> l(m_);
      if (count_ != handled_) { handled_ = count_; p = msg_.point; fresh = true; }
    }
    if (fresh) {
      last_msg_ = now;
      const double ex = p.x - ctx_->align_target_x, y = p.y;
      if (std::fabs(ex) < ctx_->align_tol_x && std::fabs(y) < ctx_->align_tol_y) {
        lin_ = ang_ = 0.0;
        if (++ok_ >= 3) { finish(); return BT::NodeStatus::SUCCESS; }
      } else {
        ok_ = 0;
        lin_ = ang_ = 0.0;
        if (std::fabs(y) > ctx_->align_tol_y) {          // 1) rotate until the cube is centred
          const double bearing = std::atan2(y, p.x);
          ang_ = std::copysign(std::clamp(std::fabs(1.0 * bearing), 0.05, 0.2), bearing);
        } else {                                          // 2) drive until at the right distance
          lin_ = std::copysign(std::clamp(std::fabs(0.8 * ex), 0.01, 0.04), ex);
        }
      }
    }
    if (std::chrono::duration<double>(now - last_msg_).count() > 1.0) { lin_ = ang_ = 0.0; }   // lost cube: stop
    if (std::chrono::duration<double>(now - last_msg_).count() > 8.0) {
      RCLCPP_ERROR(ctx_->node->get_logger(), "Cube lost during alignment");
      finish(); return BT::NodeStatus::FAILURE;
    }
    drive(lin_, ang_);
    return BT::NodeStatus::RUNNING;
  }

  void onHalted() override { finish(); }

private:
  void drive(double lin, double ang)
  {
    geometry_msgs::msg::Twist t; t.linear.x = lin; t.angular.z = ang;
    ctx_->cmd_vel_pub->publish(t);
  }
  void finish() { sub_.reset(); drive(0, 0); }

  ContextPtr ctx_;
  rclcpp::Subscription<geometry_msgs::msg::PointStamped>::SharedPtr sub_;
  std::mutex m_;
  geometry_msgs::msg::PointStamped msg_;
  int count_{0}, handled_{0}, ok_{0};
  double lin_{0}, ang_{0};
  std::chrono::steady_clock::time_point start_, last_msg_;
};

}  // namespace mobman_bt
