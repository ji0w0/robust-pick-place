// 시뮬레이터 없이, 큐브와 테이블을 직접 그린 영상으로 위치 계산을 확인한다.
#include <cmath>
#include <functional>
#include <limits>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

#include "cube_vision/cube_detector.hpp"

using cube_vision::Status;
using Eigen::Vector3d;

namespace {

constexpr int kWidth = 640, kHeight = 480;
constexpr double kHalf = 0.025;
const cube_vision::Intrinsics kCamera{615.0, 615.0, 320.0, 240.0};
const cv::Vec3b kRed(200, 40, 30), kBrown(140, 107, 77), kGray(200, 200, 200);

// isaac_scene/camera/camera_geometry.py에서 고른 자리와 같다.
Eigen::Isometry3d cameraPose() {
  const Vector3d target(0.45, -0.08, 0.03);
  const double e = 35.0 * M_PI / 180;
  const Vector3d eye = target + Vector3d(std::cos(e), 0.0, std::sin(e));
  const Vector3d forward = (target - eye).normalized();
  const Vector3d right = forward.cross(Vector3d::UnitZ()).normalized();
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  pose.linear().col(0) = right;
  pose.linear().col(1) = forward.cross(right);
  pose.linear().col(2) = forward;
  pose.translation() = eye;
  return pose;
}

struct Images {
  cv::Mat color = cv::Mat(kHeight, kWidth, CV_8UC3);
  cv::Mat depth = cv::Mat(kHeight, kWidth, CV_32FC1);
};

Eigen::Isometry3d cubeAt(double x, double y, double yaw, double z = kHalf) {
  return Eigen::Translation3d(x, y, z) * Eigen::AngleAxisd(yaw, Vector3d::UnitZ());
}

// 픽셀마다 가운데로 광선을 쏴서 테이블(z=0)과 큐브 중 먼저 닿는 것을 그린다.
Images render(const Eigen::Isometry3d& cube) {
  Images out;
  const auto camera = cameraPose();
  const auto cube_from_camera = cube.inverse() * camera;
  const Vector3d o = cube_from_camera.translation();
  for (int v = 0; v < kHeight; ++v) {
    for (int u = 0; u < kWidth; ++u) {
      const Vector3d ray((u + 0.5 - kCamera.cx) / kCamera.fx, (v + 0.5 - kCamera.cy) / kCamera.fy, 1.0);
      const double table = -camera.translation().z() / (camera.linear() * ray).z();
      const Vector3d d = cube_from_camera.linear() * ray;
      double enter = 0.0, leave = std::numeric_limits<double>::infinity();
      for (int i = 0; i < 3; ++i) {
        const double a = (-kHalf - o[i]) / d[i], b = (kHalf - o[i]) / d[i];
        enter = std::max(enter, std::min(a, b));
        leave = std::min(leave, std::max(a, b));
      }
      const bool hit = enter < leave;
      out.color.at<cv::Vec3b>(v, u) = hit ? kRed : kBrown;
      out.depth.at<float>(v, u) = static_cast<float>(hit ? enter : table);
    }
  }
  return out;
}

cube_vision::Detection detect(const Images& images) {
  return cube_vision::detectCube(images.color, images.depth, kCamera, cameraPose());
}

double errorMm(const cube_vision::Detection& found, const Eigen::Isometry3d& cube) {
  return (found.center - cube.translation()).norm() * 1e3;
}

// 큐브 쪽의 일부를 카메라 앞 가까이에 있는 회색 물체로 덮는다.
void cover(Images& images, const std::function<bool(int, int)>& covered) {
  for (int v = 0; v < kHeight; ++v)
    for (int u = 0; u < kWidth; ++u)
      if (covered(u, v)) {
        images.color.at<cv::Vec3b>(v, u) = kGray;
        images.depth.at<float>(v, u) = 0.6f;
      }
}

cv::Rect redBox(const Images& images) {
  cv::Mat mask;
  cv::inRange(images.color, cv::Scalar(200, 40, 30), cv::Scalar(200, 40, 30), mask);
  return cv::boundingRect(mask);
}

}  // namespace

TEST(CubeDetector, FindsCubeEverywhereItIsPlaced) {
  for (double x : {0.35, 0.45, 0.55})
    for (double y : {-0.35, -0.10, 0.05, 0.20})
      for (double deg : {-44.0, -30.0, -10.0, 0.0, 20.0, 40.0}) {
        const auto cube = cubeAt(x, y, deg * M_PI / 180);
        const auto found = detect(render(cube));
        ASSERT_EQ(found.status, Status::kFound) << x << " " << y << " " << deg << " " << found.visible_top;
        EXPECT_LT(errorMm(found, cube), 2.0) << x << " " << y << " " << deg;
        const double yaw_error = std::remainder(found.yaw - deg * M_PI / 180, M_PI / 2);
        EXPECT_LT(std::abs(yaw_error) * 180 / M_PI, 4.0) << x << " " << y << " " << deg;
      }
}

TEST(CubeDetector, FindsLiftedCube) {
  const auto cube = cubeAt(0.45, 0.0, 0.2, 0.15);
  const auto found = detect(render(cube));
  ASSERT_EQ(found.status, Status::kFound);
  EXPECT_LT(errorMm(found, cube), 2.0);
}

TEST(CubeDetector, FarEdgeMixedWithTableColorDoesNotShiftCenter) {
  const auto cube = cubeAt(0.45, 0.0, 0.0);
  auto images = render(cube);
  images.color.row(redBox(images).y).setTo(cv::Scalar(140, 107, 77));
  const auto found = detect(images);
  ASSERT_EQ(found.status, Status::kFound);
  EXPECT_LT(errorMm(found, cube), 2.0);
}

// 가리는 물체를 조금씩 밀어 넣는다. 가려진 채로 내보낸 위치가 있으면 그 오차도 작아야 한다.
TEST(CubeDetector, HiddenCubeIsNeverReportedWrong) {
  for (double deg : {0.0, 25.0, 45.0}) {
    const auto cube = cubeAt(0.45, 0.0, deg * M_PI / 180);
    const auto clean = render(cube);
    const auto box = redBox(clean);
    for (int side = 0; side < 4; ++side) {
      const int length = side < 2 ? box.width : box.height;
      for (int n = 0; n <= length; ++n) {
        auto images = clean;
        cover(images, [&](int u, int v) {
          return side == 0   ? u < box.x + n
                 : side == 1 ? u >= box.br().x - n
                 : side == 2 ? v < box.y + n
                             : v >= box.br().y - n;
        });
        const auto found = detect(images);
        if (found.status == Status::kFound) {
          EXPECT_LT(errorMm(found, cube), 3.0) << deg << " side " << side << " n " << n;
        }
        // 아래쪽(side 3)은 옆면부터 가리므로 윗면은 더 늦게 가려진다.
        if (side != 3 && n > length / 4) {
          EXPECT_NE(found.status, Status::kFound) << deg << " side " << side << " n " << n;
        }
      }
    }
  }
}

TEST(CubeDetector, FingerAcrossTheMiddleIsHidden) {
  auto images = render(cubeAt(0.45, 0.0, 0.0));
  const auto box = redBox(images);
  const int middle = box.x + box.width / 2;
  cover(images, [&](int u, int) { return std::abs(u - middle) < 3; });
  EXPECT_NE(detect(images).status, Status::kFound);
}

TEST(CubeDetector, TiltedCubeHasNoTop) {
  const Eigen::Isometry3d cube =
      Eigen::Translation3d(0.45, 0.0, 0.04) * Eigen::AngleAxisd(0.35, Vector3d::UnitY());
  EXPECT_NE(detect(render(cube)).status, Status::kFound);
}

TEST(CubeDetector, NoCubeNoDetection) {
  EXPECT_EQ(detect(render(cubeAt(5.0, 0.0, 0.0))).status, Status::kNoCube);
}

TEST(CubeDetector, MissingDepthIsNotUsed) {
  auto images = render(cubeAt(0.45, 0.0, 0.0));
  images.depth.setTo(std::numeric_limits<float>::infinity());
  EXPECT_NE(detect(images).status, Status::kFound);
  images.depth.setTo(0.0f);
  EXPECT_NE(detect(images).status, Status::kFound);
}
