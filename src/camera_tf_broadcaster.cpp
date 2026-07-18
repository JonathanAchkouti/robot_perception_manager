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
    // Load the six extrinsic parameters from YAML (with sane defaults)
    tx_ = this->declare_parameter<double>("tx", 0.0);
    ty_ = this->declare_parameter<double>("ty", 0.0);
    tz_ = this->declare_parameter<double>("tz", 0.0);
    roll_ = this->declare_parameter<double>("roll", 0.0);
    pitch_ = this->declare_parameter<double>("pitch", 0.0);
    yaw_ = this->declare_parameter<double>("yaw", 0.0);

    // Create the broadcaster that publishes transforms which do not change over time
    static_broadcaster_ =
      std::make_shared<tf2_ros::StaticTransformBroadcaster>(this);

    publish_camera_transform();

    RCLCPP_INFO(
      this->get_logger(),
      "Published static transform base_link -> camera_optical_frame "
      "(tx=%.3f ty=%.3f tz=%.3f roll=%.3f pitch=%.3f yaw=%.3f)",
      tx_, ty_, tz_, roll_, pitch_, yaw_);
  }

private:
  void publish_camera_transform()
  {
    geometry_msgs::msg::TransformStamped transform;

    // Identify the parent and child coordinate frames
    transform.header.stamp = this->get_clock()->now();
    transform.header.frame_id = "base_link";
    transform.child_frame_id = "camera_optical_frame";

    // Position of the camera relative to the base, from YAML
    transform.transform.translation.x = tx_;
    transform.transform.translation.y = ty_;
    transform.transform.translation.z = tz_;

    // Orientation of the camera relative to the base, from YAML
    tf2::Quaternion quaternion;
    quaternion.setRPY(roll_, pitch_, yaw_);

    transform.transform.rotation.x = quaternion.x();
    transform.transform.rotation.y = quaternion.y();
    transform.transform.rotation.z = quaternion.z();
    transform.transform.rotation.w = quaternion.w();

    // Static transforms only need to be sent once
    static_broadcaster_->sendTransform(transform);
  }

  double tx_;
  double ty_;
  double tz_;
  double roll_;
  double pitch_;
  double yaw_;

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
