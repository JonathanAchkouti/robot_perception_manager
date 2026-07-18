#include <memory>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/LinearMath/Quaternion.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

class CameraTfBroadcaster : public rclcpp::Node
{
public:
  CameraTfBroadcaster()
  : Node("camera_tf_broadcaster")
  {
    // Create the broadcaster that publishes transforms which do not change over time
    static_broadcaster_ =
      std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    publish_camera_transform();

    RCLCPP_INFO(
      this->get_logger(),
      "Published static transform from base_link to camera_link");
  }

private:
  void publish_camera_transform()
  {
    geometry_msgs::msg::TransformStamped transform;

    // Identify the parent and child coordinate frames
    transform.header.stamp = this->get_clock()->now();
    transform.header.frame_id = "base_link";
    transform.child_frame_id = "camera_link";

    // Position the camera 20 cm forward and 50 cm above the robot base
    transform.transform.translation.x = 0.2;
    transform.transform.translation.y = 0.0;
    transform.transform.translation.z = 0.5;

    // Keep the camera aligned with the base frame
    tf2::Quaternion quaternion;
    quaternion.setRPY(0.0, 0.0, 0.0);

    transform.transform.rotation.x = quaternion.x();
    transform.transform.rotation.y = quaternion.y();
    transform.transform.rotation.z = quaternion.z();
    transform.transform.rotation.w = quaternion.w();

    // Static transforms only need to be sent once
    static_broadcaster_->sendTransform(transform);
  }

  std::shared_ptr<tf2_ros::StaticTransformBroadcaster>
    static_broadcaster_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CameraTfBroadcaster>());
  rclcpp::shutdown();
  return 0;
}
