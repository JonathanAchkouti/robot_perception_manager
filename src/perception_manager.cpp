#include <functional>
#include <memory>
#include <string>

#include "rclcpp/rclcpp.hpp"

#include "robot_perception_manager/msg/detection.hpp"
#include "robot_perception_manager/srv/set_confidence_threshold.hpp"

class PerceptionManager : public rclcpp::Node
{
public:
  PerceptionManager()
  : Node("perception_manager")
  {
    // Declare the confidence threshold parameter with a default value of 0.5
    confidence_threshold_ =
      this->declare_parameter<double>("confidence_threshold", 0.5);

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

    RCLCPP_INFO(
      this->get_logger(),
      "Perception manager started with confidence threshold %.2f",
      confidence_threshold_);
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

    // Update both the ROS parameter and the local stored value
    this->set_parameter(
      rclcpp::Parameter(
        "confidence_threshold",
        static_cast<double>(request->threshold)));

    confidence_threshold_ = request->threshold;

    response->success = true;
    response->message = "Confidence threshold updated";

    RCLCPP_INFO(
      this->get_logger(),
      "Confidence threshold updated to %.2f",
      confidence_threshold_);
  }

  double confidence_threshold_;

  rclcpp::Publisher<
    robot_perception_manager::msg::Detection>::SharedPtr
    detection_publisher_;

  rclcpp::Service<
    robot_perception_manager::srv::SetConfidenceThreshold>::SharedPtr
    confidence_service_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PerceptionManager>());
  rclcpp::shutdown();
  return 0;
}
