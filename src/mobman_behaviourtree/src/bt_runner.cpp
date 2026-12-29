// Task executor.
//   action  /fetch_cube            FetchCube{color: red|green|blue}   <- task manager GUI
//   cancel  (cancel that goal)     -> stops everything, robot returns to its start position
//   service /bt_runner/estop       std_srvs/SetBool (true = hold everything, false = resume)
#include <atomic>
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <behaviortree_cpp/bt_factory.h>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_srvs/srv/set_bool.hpp>

#include "mobman_behaviourtree/action/fetch_cube.hpp"
#include "mobman_behaviourtree/bt_nodes.hpp"

using FetchCube = mobman_behaviourtree::action::FetchCube;
using GoalHandle = rclcpp_action::ServerGoalHandle<FetchCube>;

class BtRunner : public rclcpp::Node
{
public:
  BtRunner()
  : Node("bt_runner",
      rclcpp::NodeOptions().automatically_declare_parameters_from_overrides(true)) {}

  void init()
  {
    ctx_ = std::make_shared<mobman_bt::Context>();
    ctx_->node = shared_from_this();
    ctx_->cmd_vel_pub = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);

    // ---- fixed poses ----
    setPose("home", param<std::vector<double>>("home_pose", {0.0, 0.0, 0.0}));
    setPose("base", param<std::vector<double>>("base_pose", {0.0, -1.6, -1.5708}));

    // ---- cubes: approach pose = cube position moved back by approach_distance along its heading ----
    colors_ = param<std::vector<std::string>>("cube_colors", {"red", "green", "blue"});
    const double d = param<double>("approach_distance", 0.55);
    for (const auto & c : colors_) {
      const auto v = param<std::vector<double>>("cubes." + c, {});
      if (v.size() != 3) { RCLCPP_ERROR(get_logger(), "cubes.%s must be [x, y, yaw] (see cubes.yaml)", c.c_str()); continue; }
      const double approach_x = v[0] - d * std::cos(v[2]);
      const double approach_y = v[1] - d * std::sin(v[2]);
      const double facing_yaw = std::atan2(v[1] - approach_y, v[0] - approach_x);
      ctx_->poses["pick_" + c] = {approach_x, approach_y, facing_yaw};
      RCLCPP_INFO(get_logger(), "%s cube at (%.2f, %.2f) -> approach pose (%.2f, %.2f)", c.c_str(),
        v[0], v[1], approach_x, approach_y);
    }

    // ---- placing / camera ----
    place_ = param<std::vector<double>>("place_xyz", {0.246, 0.0, 0.010});
    place_off_ = param<std::vector<double>>("place_y_offsets", {0.05, 0.0, -0.05});
    ctx_->use_camera = param<bool>("use_camera", true);
    const auto fp = param<std::vector<double>>("fixed_pick", {0.246, 0.0, 0.0125});
    if (fp.size() == 3) ctx_->fixed_pick = {fp[0], fp[1], fp[2]};
    ctx_->cube_topic_prefix = param<std::string>("cube_topic_prefix", "/cube_position/");
    ctx_->camera_timeout = param<double>("camera_timeout", 6.0);
    ctx_->pick_z = param<double>("pick_z", 0.0125);
    ctx_->pick_z_offset = param<double>("pick_z_offset", 0.06);
    ctx_->align_target_x = param<double>("align_target_x", 0.246);
    ctx_->align_tol_x = param<double>("align_tol_x", 0.01);
    ctx_->align_tol_y = param<double>("align_tol_y", 0.01);
    ctx_->align_timeout = param<double>("align_timeout", 40.0);

    // ---- behavior tree ----
    factory_.registerNodeType<mobman_bt::NavigateTo>("NavigateTo", ctx_);
    factory_.registerNodeType<mobman_bt::ArmTaskNode>("ArmTask", ctx_);
    factory_.registerNodeType<mobman_bt::GetCubePosition>("GetCubePosition", ctx_);
    factory_.registerNodeType<mobman_bt::AlignToCube>("AlignToCube", ctx_);
    factory_.registerBehaviorTreeFromFile(param<std::string>("tree_file", ""));

    // ---- interfaces ----
    server_ = rclcpp_action::create_server<FetchCube>(
      this, "fetch_cube",
      [this](const rclcpp_action::GoalUUID &, std::shared_ptr<const FetchCube::Goal> g) {
        if (ctx_->poses.find("pick_" + g->color) == ctx_->poses.end()) {
          RCLCPP_ERROR(get_logger(), "Unknown colour '%s'", g->color.c_str());
          return rclcpp_action::GoalResponse::REJECT;
        }
        if (busy_.exchange(true)) {
          RCLCPP_WARN(get_logger(), "Busy: a task is already running");
          return rclcpp_action::GoalResponse::REJECT;
        }
        cancel_requested_ = false;
        return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
      },
      [this](std::shared_ptr<GoalHandle>) {
        // Keep this separate from gh->is_canceling(): the execute thread may
        // be inside an action callback when the GUI sends the cancel request.
        cancel_requested_ = true;
        stopBase();
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](std::shared_ptr<GoalHandle> gh) { std::thread([this, gh]() { execute(gh); }).detach(); });

    estop_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/estop",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
      std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        ctx_->estop = req->data;
        if (req->data) stopBase();
        res->success = true;
        res->message = req->data ? "E-STOP engaged (paused)" : "E-STOP released (resuming)";
        RCLCPP_WARN(get_logger(), "%s", res->message.c_str());
      });
    cancel_srv_ = create_service<std_srvs::srv::SetBool>(
      "~/cancel",
      [this](const std::shared_ptr<std_srvs::srv::SetBool::Request> req,
      std::shared_ptr<std_srvs::srv::SetBool::Response> res) {
        if (!req->data) {
          res->success = false;
          res->message = "Send true to cancel the active task";
          return;
        }
        if (!busy_) {
          res->success = false;
          res->message = "No active task";
          return;
        }
        cancel_requested_ = true;
        stopBase();
        res->success = true;
        res->message = "Cancellation requested; returning to home pose";
        RCLCPP_WARN(get_logger(), "%s", res->message.c_str());
      });
    RCLCPP_INFO(get_logger(), "bt_runner ready. Waiting for /fetch_cube goals.");
  }

private:
  template<typename T>
  T param(const std::string & n, const T & def)
  {
    if (!has_parameter(n)) declare_parameter<T>(n, def);
    return get_parameter(n).get_value<T>();
  }
  void setPose(const std::string & n, const std::vector<double> & v)
  {
    if (v.size() == 3) ctx_->poses[n] = {v[0], v[1], v[2]};
    else RCLCPP_ERROR(get_logger(), "pose '%s' must be [x, y, yaw]", n.c_str());
  }
  void stopBase() { ctx_->cmd_vel_pub->publish(geometry_msgs::msg::Twist()); }

  BT::NodeStatus runTree(const std::string & id, const std::string & color,
    const std::shared_ptr<GoalHandle> & gh, bool allow_cancel, bool & cancelled)
  {
    BT::NodeStatus st = BT::NodeStatus::FAILURE;
    try {
      auto tree = factory_.createTree(id);
      auto bb = tree.rootBlackboard();
      bb->set("cube_color", color);
      bb->set("pick_location", "pick_" + color);
      size_t idx = 0;
      for (size_t i = 0; i < colors_.size(); ++i) if (colors_[i] == color) idx = i;
      bb->set("place_x", place_[0]);
      bb->set("place_y", place_[1] + (idx < place_off_.size() ? place_off_[idx] : 0.0));
      bb->set("place_z", place_[2]);
      std::string last;
      while (rclcpp::ok()) {
        if (allow_cancel && (cancel_requested_ || gh->is_canceling())) {
          cancelled = true;
          RCLCPP_WARN(get_logger(), "Cancel received; halting current tree and starting ReturnHome");
          tree.haltTree();
          stopBase();
          std::this_thread::sleep_for(std::chrono::milliseconds(250));
          return BT::NodeStatus::FAILURE;
        }
        st = tree.tickOnce();
        const std::string step = ctx_->getStep();
        if (step != last) {
          last = step;
          auto fb = std::make_shared<FetchCube::Feedback>();
          fb->current_step = step;
          gh->publish_feedback(fb);
        }
        if (st != BT::NodeStatus::RUNNING) break;
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
      }
      tree.haltTree();
    } catch (const std::exception & e) {
      RCLCPP_ERROR(get_logger(), "Tree '%s' error: %s", id.c_str(), e.what());
      st = BT::NodeStatus::FAILURE;
    }
    return st;
  }

  void execute(std::shared_ptr<GoalHandle> gh)
  {
    const std::string color = gh->get_goal()->color;
    RCLCPP_INFO(get_logger(), "Task: fetch %s cube", color.c_str());
    auto result = std::make_shared<FetchCube::Result>();
    bool cancelled = false, dummy = false;
    const auto st = runTree("FetchCube", color, gh, true, cancelled);
    const std::string failed_step = ctx_->getStep();
    if (cancelled || st != BT::NodeStatus::SUCCESS) {
      RCLCPP_WARN(get_logger(), cancelled ? "Cancelled -> returning to start" : "Failed -> returning to start");
      runTree("ReturnHome", color, gh, false, dummy);   // if E-stop is engaged it waits for the release
    }
    if (cancelled) {
      result->success = false; result->message = "Cancelled by user; robot returned to start";
      gh->canceled(result);
    } else if (st == BT::NodeStatus::SUCCESS) {
      result->success = true; result->message = "Cube delivered, robot back at start";
      gh->succeed(result);
    } else {
      result->success = false; result->message = "Failed at: " + failed_step + " (after 3 attempts); robot returned to start";
      gh->abort(result);
    }
    busy_ = false;
    cancel_requested_ = false;
  }

  mobman_bt::ContextPtr ctx_;
  BT::BehaviorTreeFactory factory_;
  std::vector<std::string> colors_;
  std::vector<double> place_, place_off_;
  rclcpp_action::Server<FetchCube>::SharedPtr server_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr estop_srv_;
  rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr cancel_srv_;
  std::atomic_bool busy_{false};
  std::atomic_bool cancel_requested_{false};
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<BtRunner>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions(), 4);
  executor.add_node(node);
  std::thread spinner([&executor]() { executor.spin(); });
  node->init();
  spinner.join();
  rclcpp::shutdown();
  return 0;
}
