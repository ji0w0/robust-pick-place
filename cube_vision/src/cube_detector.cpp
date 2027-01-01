#include "cube_vision/cube_detector.hpp"

#include <algorithm>
#include <cmath>
#include <vector>

#include <opencv2/imgproc.hpp>

namespace cube_vision {

namespace {

struct Point {
  Eigen::Vector3d position;  // 베이스 좌표
  double area;               // 이 픽셀이 수평면에서 덮는 넓이 [m²]
};

cv::Mat redMask(const cv::Mat& color) {
  cv::Mat mask(color.size(), CV_8U);
  for (int v = 0; v < color.rows; ++v) {
    const auto* in = color.ptr<cv::Vec3b>(v);
    auto* out = mask.ptr<uchar>(v);
    for (int u = 0; u < color.cols; ++u) {
      // 밝기가 아니라 다른 색과의 비율로 본다. 그늘진 옆면도 같은 덩어리로 잡힌다.
      const int r = in[u][0], g = in[u][1], b = in[u][2];
      out[u] = r > 60 && 2 * r > 3 * g && 2 * r > 3 * b ? 255 : 0;
    }
  }
  return mask;
}

// 점이 가장 많이 모인 높이. 윗면은 모든 점의 높이가 같고, 옆면은 높이가 고르게 퍼진다.
double densestHeight(std::vector<double> z, double tolerance) {
  std::sort(z.begin(), z.end());
  std::size_t best = 0, best_first = 0;
  for (std::size_t first = 0, last = 0; last < z.size(); ++last) {
    while (z[last] - z[first] > 2 * tolerance) ++first;
    if (last - first + 1 > best) {
      best = last - first + 1;
      best_first = first;
    }
  }
  return z[best_first + best / 2];
}

}  // namespace

const char* toString(Status status) {
  switch (status) {
    case Status::kFound: return "found";
    case Status::kNoCube: return "no_cube";
    case Status::kTopHidden: return "top_hidden";
    case Status::kWrongShape: return "wrong_shape";
  }
  return "unknown";
}

Detection detectCube(const cv::Mat& color, const cv::Mat& depth, const Intrinsics& k,
                     const Eigen::Isometry3d& base_from_camera, const Params& params) {
  CV_Assert(color.type() == CV_8UC3 && depth.type() == CV_32FC1 && color.size() == depth.size());
  Detection out;

  cv::Mat labels, stats, centroids;
  const int count = cv::connectedComponentsWithStats(redMask(color), labels, stats, centroids);
  int cube = 0;
  for (int i = 1; i < count; ++i)
    if (stats.at<int>(i, cv::CC_STAT_AREA) >
        (cube ? stats.at<int>(cube, cv::CC_STAT_AREA) : params.min_pixels - 1))
      cube = i;
  if (cube == 0) return out;

  // 색이 테이블과 섞인 가장자리 픽셀은 빨간색으로 잡히지 않는다. 한 픽셀 넓혀서 후보에 넣고,
  // 윗면인지는 아래에서 높이로 정한다. 빼면 중심이 카메라 쪽으로 1~2 mm 치우친다.
  const cv::Mat red = labels == cube;
  cv::Mat candidates;
  cv::dilate(red, candidates, cv::Mat::ones(3, 3, CV_8U));

  const Eigen::Vector3d up_in_camera = base_from_camera.linear().transpose() * Eigen::Vector3d::UnitZ();
  const cv::Rect box = cv::Rect(stats.at<int>(cube, cv::CC_STAT_LEFT) - 1, stats.at<int>(cube, cv::CC_STAT_TOP) - 1,
                                stats.at<int>(cube, cv::CC_STAT_WIDTH) + 2,
                                stats.at<int>(cube, cv::CC_STAT_HEIGHT) + 2) &
                       cv::Rect(0, 0, color.cols, color.rows);
  std::vector<Point> points;
  std::vector<double> red_heights;
  for (int v = box.y; v < box.br().y; ++v) {
    for (int u = box.x; u < box.br().x; ++u) {
      const float z = depth.at<float>(v, u);
      if (!candidates.at<uchar>(v, u) || !std::isfinite(z) || z <= 0.0f) continue;
      // 픽셀 번호는 왼쪽 위 모서리부터 세므로 가운데는 0.5를 더한 곳이다.
      const Eigen::Vector3d ray((u + 0.5 - k.cx) / k.fx, (v + 0.5 - k.cy) / k.fy, 1.0);
      const double area = z * z / (k.fx * k.fy * std::max(std::abs(up_in_camera.dot(ray)), 1e-6));
      points.push_back({base_from_camera * (ray * z), area});
      if (red.at<uchar>(v, u)) red_heights.push_back(points.back().position.z());
    }
  }
  if (red_heights.empty()) return out;
  const double top = densestHeight(red_heights, params.plane_tolerance);

  std::vector<cv::Point2f> face;  // [mm] 단위가 너무 작으면 minAreaRect의 float 계산이 거칠어진다.
  double area = 0.0, height = 0.0;
  const Eigen::Vector3d origin = points.front().position;
  for (const auto& p : points) {
    if (std::abs(p.position.z() - top) > params.plane_tolerance) continue;
    face.emplace_back((p.position.x() - origin.x()) * 1e3, (p.position.y() - origin.y()) * 1e3);
    area += p.area;
    height += p.position.z();
  }
  out.visible_top = area / (params.cube_size * params.cube_size);
  if (out.visible_top < params.min_visible_top) {
    out.status = Status::kTopHidden;
    return out;
  }

  const cv::RotatedRect rect = cv::minAreaRect(face);
  if (out.visible_top > params.max_visible_top ||
      std::max(rect.size.width, rect.size.height) > params.max_side * 1e3) {
    out.status = Status::kWrongShape;
    return out;
  }
  // 점의 평균이 아니라 사각형의 가운데를 쓴다. 가까운 쪽에 픽셀이 더 많아 평균은 카메라 쪽으로 치우친다.
  out.center = {origin.x() + rect.center.x * 1e-3, origin.y() + rect.center.y * 1e-3,
                height / face.size() - params.cube_size / 2};
  out.yaw = std::remainder(rect.angle * M_PI / 180.0, M_PI / 2);
  out.status = Status::kFound;
  return out;
}

}  // namespace cube_vision
