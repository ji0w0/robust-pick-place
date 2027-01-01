#pragma once

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace cube_vision {

// 왜곡 없는 카메라. sensor_msgs/CameraInfo의 K와 같은 값이다.
struct Intrinsics {
  double fx, fy, cx, cy;
};

enum class Status {
  kFound,
  kNoCube,       // 빨간 물체가 없거나 너무 작게 보인다
  kTopHidden,    // 윗면이 가려졌거나, 큐브가 기울어 평평한 윗면이 없다
  kWrongShape,   // 윗면이 5 cm 정사각형이 아니다
};
const char* toString(Status status);

struct Detection {
  Status status{Status::kNoCube};
  // 아래 값은 kFound일 때만 위치로 쓴다.
  Eigen::Vector3d center{Eigen::Vector3d::Zero()};  // 큐브 중심 [m, 로봇 베이스 좌표]
  double yaw{0.0};              // [rad] 큐브는 90도마다 같은 모양이라 -45~45도로 나타낸다
  double visible_top{0.0};      // 윗면 중 보이는 넓이의 비율. 1이면 전부 보인다
};

struct Params {
  double cube_size{0.05};       // [m]
  int min_pixels{100};          // 이보다 작은 빨간 덩어리는 큐브로 보지 않는다
  // [m] 윗면 높이에서 이 안에 있는 점을 윗면으로 본다. 넓게 잡으면 앞면의 맨 윗줄이 섞여 보이는
  // 넓이가 부풀고, 그만큼 가려진 것을 놓친다. 시뮬레이터의 거리 영상에는 잡음이 없어서 가능한 값이고,
  // 실제 카메라에서는 잡음에 맞춰 다시 정해야 한다.
  double plane_tolerance{0.0005};
  // 한쪽이 5% 가려지면 중심은 많아야 그 절반인 1.25 mm 치우친다. 재확인 기준 5 mm보다 충분히 작다.
  double min_visible_top{0.95};
  double max_visible_top{1.10};       // 앞면의 윗줄이 섞이면 1을 조금 넘는다
  double max_side{0.053};       // [m] 넓이는 맞지만 길쭉한 것을 거른다
};

// color는 rgb8(CV_8UC3), depth는 카메라 앞쪽 거리 [m](CV_32FC1)이고 두 영상의 픽셀이 서로 맞아야 한다.
//
// 윗면만 쓴다. 보이는 점을 모두 평균하면 카메라 쪽 옆면 때문에 중심이 카메라 쪽으로 끌려온다.
// 윗면은 크기를 알고 있으므로, 보이는 넓이만 재면 가려졌는지도 같은 값으로 알 수 있다.
Detection detectCube(const cv::Mat& color, const cv::Mat& depth, const Intrinsics& k,
                     const Eigen::Isometry3d& base_from_camera, const Params& params = {});

}  // namespace cube_vision
