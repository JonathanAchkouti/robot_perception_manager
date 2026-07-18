#include <algorithm>
#include <atomic>
#include <chrono>
#include <functional>
#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"

#include "robot_perception_manager/action/start_detection.hpp"
#include "robot_perception_manager/msg/detection.hpp"
#include "robot_perception_manager/srv/set_confidence_threshold.hpp"

class PerceptionManager : public rclcpp::Node
{
public:
  using StartDetection =
    robot_perception_manager::action::StartDetection;

  using GoalHandleStartDetection =
    rclcpp_action::ServerGoalHandle<StartDetection>;

  PerceptionManager()
  : Node("perception_manager")
  {
    // Declare the confidence threshold parameter with a default value of 0.5
    confidence_threshold_.store(
      this->declare_parameter<double>("confidence_threshold", 0.5));

    // Create the detection publisher
    detection_publisher_ =
      this->create_publisher<robot_perception_manager::msg::Detection>(
      "/detections", 10);

    // Create the service used to update the confidence threshold
    confidence_service_ =
      this->create_service<
      robot_perception_manager::srv::SetConfidenceThreshold>(
      "/set_confidence",
      std::bind(
        &PerceptionManager::set_confidence_callback,
        this,
        std::placeholders::_1,
        std::placeholders::_2));

    // Store the action server as a class member so it remains available
    action_server_ =
      rclcpp_action::create_server<StartDetection>(
      this,
      "/start_detection",
      std::bind(
        &PerceptionManager::handle_goal,
        this,
        std::placeholders::_1,
        std::placeholders::_2),
      std::bind(
        &PerceptionManager::handle_cancel,
        this,
        std::placeholders::_1),
      std::bind(
        &PerceptionManager::handle_accepted,
        this,
        std::placeholders::_1));

    RCLCPP_INFO(
      this->get_logger(),
      "Perception manager started with confidence threshold %.2f",
      confidence_threshold_.load());
  }

  ~PerceptionManager() override
  {
    // Make sure the worker thread is never left dangling on shutdown
    preempt_requested_.store(true);
    if (execution_thread_.joinable()) {
      execution_thread_.join();
    }
  }

private:
  void set_confidence_callback(
    const std::shared_ptr<
      robot_perception_manager::srv::SetConfidenceThreshold::Request> request,
    std::shared_ptr<
      robot_perception_manager::srv::SetConfidenceThreshold::Response> response)
  {
    // Reject values outside the valid confidence range
    if (request->threshold < 0.0F || request->threshold > 1.0F) {
      response->success = false;
      response->message =
        "Threshold must be between 0.0 and 1.0";

      RCLCPP_WARN(
        this->get_logger(),
        "Rejected invalid confidence threshold: %.2f",
        request->threshold);

      return;
    }

    // Update both the ROS parameter and the local stored value.
    // confidence_threshold_ is std::atomic because it is read from the
    // action's worker thread while it may be written here concurrently.
    this->set_parameter(
      rclcpp::Parameter(
        "confidence_threshold",
        static_cast<double>(request->threshold)));

    confidence_threshold_.store(request->threshold);

    response->success = true;
    response->message = "Confidence threshold updated";

    RCLCPP_INFO(
      this->get_logger(),
      "Confidence threshold updated to %.2f",
      confidence_threshold_.load());
  }

  rclcpp_action::GoalResponse handle_goal(
    const rclcpp_action::GoalUUID &,
    std::shared_ptr<const StartDetection::Goal> goal)
  {
    // Reject goals that do not specify a target class
    if (goal->target_class.empty()) {
      RCLCPP_WARN(
        this->get_logger(),
        "Rejected detection goal with an empty target class");

      return rclcpp_action::GoalResponse::REJECT;
    }

    // Always accept: a goal arriving while another is running preempts it
    // (see handle_accepted), it is never rejected just for being busy.
    RCLCPP_INFO(
      this->get_logger(),
      "Accepted detection goal for target class: %s",
      goal->target_class.c_str());

    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  rclcpp_action::CancelResponse handle_cancel(
    const std::shared_ptr<GoalHandleStartDetection>)
  {
    // Allow the client to stop the active detection operation
    RCLCPP_INFO(
      this->get_logger(),
      "Received request to cancel detection");

    return rclcpp_action::CancelResponse::ACCEPT;
  }

  void handle_accepted(
    const std::shared_ptr<GoalHandleStartDetection> goal_handle)
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);

    // Preempt: if a goal is still running, signal it and wait for its
    // worker thread to exit before starting the new one. The node is
    // never restarted.
    if (active_goal_handle_ && active_goal_handle_->is_active()) {
      RCLCPP_INFO(
        this->get_logger(),
        "New goal received - preempting the active goal");

      preempt_requested_.store(true);

      if (execution_thread_.joinable()) {
        execution_thread_.join();
      }

      preempt_requested_.store(false);
    }

    active_goal_handle_ = goal_handle;

    execution_thread_ = std::thread(
      &PerceptionManager::execute_detection,
      this,
      goal_handle);
  }

  void execute_detection(
    const std::shared_ptr<GoalHandleStartDetection> goal_handle)
  {
    const auto goal = goal_handle->get_goal();
    auto feedback = std::make_shared<StartDetection::Feedback>();
    auto result = std::make_shared<StartDetection::Result>();

    // Detections publish at ~10 Hz (every loop tick). Feedback is a
    // separate, slower rate: every 0.2 s -> every 2nd detection tick.
    rclcpp::Rate loop_rate(10.0);
    constexpr int kFeedbackEveryNTicks = 2;

    int32_t detection_count = 0;
    int32_t ticks_since_feedback = 0;

    RCLCPP_INFO(
      this->get_logger(),
      "Detection started for target class: %s",
      goal->target_class.c_str());

    static std::mt19937 generator(std::random_device{}());

    while (rclcpp::ok()) {
      const bool preempted = preempt_requested_.load();
      const bool client_canceled = goal_handle->is_canceling();

      if (preempted) {
        // Being replaced by a new goal: report CANCELED and return
        // immediately. handle_accepted() is holding goal_mutex_ and
        // joining this thread, so do NOT touch active_goal_handle_ here.
        result->total_detections = detection_count;
        result->success = false;
        goal_handle->canceled(result);

        RCLCPP_INFO(
          this->get_logger(),
          "Detection preempted after %d detections",
          detection_count);
        return;
      }

      if (client_canceled) {
        result->total_detections = detection_count;
        result->success = false;
        goal_handle->canceled(result);

        RCLCPP_INFO(
          this->get_logger(),
          "Detection canceled after %d detections",
          detection_count);

        clear_if_current(goal_handle);
        return;
      }

      // Generate a simulated detection using the current target class
      robot_perception_manager::msg::Detection detection;
      detection.class_name = goal->target_class;

      // Generate confidence values above the currently configured threshold
      std::uniform_real_distribution<float> confidence_distribution(
        static_cast<float>(confidence_threshold_.load()), 1.0F);
      detection.confidence = confidence_distribution(generator);

      // Generate a random bounding box inside normalized image coordinates
      std::uniform_real_distribution<float> position_distribution(0.0F, 0.8F);
      std::uniform_real_distribution<float> size_distribution(0.05F, 0.2F);

      detection.x_min = position_distribution(generator);
      detection.y_min = position_distribution(generator);
      detection.x_max =
        std::min(1.0F, detection.x_min + size_distribution(generator));
      detection.y_max =
        std::min(1.0F, detection.y_min + size_distribution(generator));

      // Store the generation time using the ROS clock
      detection.stamp = this->get_clock()->now();

      detection_publisher_->publish(detection);
      ++detection_count;
      ++ticks_since_feedback;

      // Report progress at its own, slower cadence (~5 Hz / 0.2 s)
      if (ticks_since_feedback >= kFeedbackEveryNTicks) {
        feedback->current_fps = 10.0F;
        feedback->detections_so_far = detection_count;
        goal_handle->publish_feedback(feedback);
        ticks_since_feedback = 0;
      }

      loop_rate.sleep();
    }

    // Abort the action if ROS shuts down before the client cancels it
    result->total_detections = detection_count;
    result->success = false;
    goal_handle->abort(result);
    clear_if_current(goal_handle);
  }

  void clear_if_current(
    const std::shared_ptr<GoalHandleStartDetection> & goal_handle)
  {
    std::lock_guard<std::mutex> lock(goal_mutex_);
    if (active_goal_handle_ == goal_handle) {
      active_goal_handle_.reset();
    }
  }

  std::atomic<double> confidence_threshold_{0.5};

  std::mutex goal_mutex_;
  std::shared_ptr<GoalHandleStartDetection> active_goal_handle_;
  std::thread execution_thread_;
  std::atomic_bool preempt_requested_{false};

  rclcpp::Publisher<
    robot_perception_manager::msg::Detection>::SharedPtr
    detection_publisher_;

  rclcpp::Service<
    robot_perception_manager::srv::SetConfidenceThreshold>::SharedPtr
    confidence_service_;

  rclcpp_action::Server<StartDetection>::SharedPtr
    action_server_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PerceptionManager>());
  rclcpp::shutdown();
  return 0;
}
