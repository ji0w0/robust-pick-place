// 고정 카메라의 색과 거리 영상을 받아 큐브 중심의 위치를 /camera/cube_pose로 내보낸다.
// 시뮬레이터의 정답인 /cube_pose와 이름을 다르게 해서, 어느 쪽을 쓰는지 헷갈리지 않게 했다.
// 큐브가 가려지면 아무것도 내보내지 않는다. 받는 쪽은 오래된 값을 버리므로 위치가 없는 것으로 안다.
#include <cmath>
#include <optional>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <message_filters/subscriber.h>
#include <message_filters/sync_policies/exact_time.h>
#include <message_filters/synchronizer.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "cube_vision/cube_detector.hpp"

using sensor_msgs::msg::Image;

namespace {

constexpr char kBaseFrame[] = "panda_link0";

class CubeDetectorNode : public rclcpp::Node {
 public:
  CubeDetectorNode() : Node("cube_detector"), tf_(get_clock()), tf_listener_(tf_) {
    pub_ = create_publisher<geometry_msgs::msg::PoseStamped>("camera/cube_pose", 10);
    info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
        "camera/camera_info", 10, [this](const sensor_msgs::msg::CameraInfo& m) {
          k_ = cube_vision::Intrinsics{m.k[0], m.k[4], m.k[2], m.k[5]};
        });
    color_sub_.subscribe(this, "camera/color/image_raw");
    depth_sub_.subscribe(this, "camera/depth/image_raw");
    sync_.registerCallback(&CubeDetectorNode::onImages, this);
  }

 private:
  void onImages(const Image::ConstSharedPtr& color, const Image::ConstSharedPtr& depth) {
    if (!k_ || !findCamera(depth->header.frame_id)) return;
    if (color->encoding != "rgb8" || depth->encoding != "32FC1" || depth->is_bigendian ||
        color->width != depth->width || color->height != depth->height) {
      RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "영상 형식이 다름: %s, %s",
                            color->encoding.c_str(), depth->encoding.c_str());
      return;
    }
    // 복사하지 않고 메시지의 메모리를 그대로 읽는다. 영상은 고치지 않는다.
    const cv::Mat rgb(color->height, color->width, CV_8UC3, const_cast<uint8_t*>(color->data.data()),
                      color->step);
    const cv::Mat z(depth->height, depth->width, CV_32FC1, const_cast<uint8_t*>(depth->data.data()),
                    depth->step);
    const auto found = cube_vision::detectCube(rgb, z, *k_, *base_from_camera_);

    if (found.status != last_status_) {
      last_status_ = found.status;
      RCLCPP_INFO(get_logger(), "%s (윗면의 %.0f%%가 보임)", toString(found.status), 100 * found.visible_top);
    }
    if (found.status != cube_vision::Status::kFound) return;

    geometry_msgs::msg::PoseStamped out;
    // 계산이 끝난 시각이 아니라 찍은 시각. 그래야 받는 쪽이 얼마나 오래된 위치인지 안다.
    out.header.stamp = depth->header.stamp;
    out.header.frame_id = kBaseFrame;
    out.pose.position.x = found.center.x();
    out.pose.position.y = found.center.y();
    out.pose.position.z = found.center.z();
    out.pose.orientation.w = std::cos(found.yaw / 2);
    out.pose.orientation.z = std::sin(found.yaw / 2);
    pub_->publish(out);
  }

  // 고정 카메라라 한 번만 찾는다.
  bool findCamera(const std::string& frame) {
    if (base_from_camera_) return true;
    try {
      base_from_camera_ = tf2::transformToEigen(tf_.lookupTransform(kBaseFrame, frame, tf2::TimePointZero));
      return true;
    } catch (const tf2::TransformException& e) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "카메라 자리를 모름: %s", e.what());
      return false;
    }
  }

  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener tf_listener_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  // 같은 장면의 두 영상은 시각이 정확히 같아서 그것만 짝짓는다. 영상이 커서 한쪽이 늦게 올 수 있으므로
  // 0.5초치(15장)를 들고 기다린다. 5장만 들고 있을 때는 팔이 움직이는 동안 절반 가까이 짝을 놓쳤다.
  using Policy = message_filters::sync_policies::ExactTime<Image, Image>;
  message_filters::Subscriber<Image> color_sub_, depth_sub_;
  message_filters::Synchronizer<Policy> sync_{Policy(15), color_sub_, depth_sub_};
  std::optional<cube_vision::Intrinsics> k_;
  std::optional<Eigen::Isometry3d> base_from_camera_;
  std::optional<cube_vision::Status> last_status_;
};

}  // namespace

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<CubeDetectorNode>());
  rclcpp::shutdown();
  return 0;
}
