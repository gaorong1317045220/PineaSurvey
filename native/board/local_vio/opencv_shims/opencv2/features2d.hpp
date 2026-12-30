#pragma once
// Fast native C++ FAST-9 corner detector shim for MaixCAM2 OpenCV 4.11 (which omits features2d).
// Replaces slow cv::goodFeaturesToTrack with a true 16-pixel Bresenham circle FAST-9 + 3x3 NMS.

#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <vector>

namespace cv {

inline void FAST(InputArray image, std::vector<KeyPoint> &keypoints, int threshold, bool nonmaxSuppression = true) {
  keypoints.clear();
  cv::Mat img = image.getMat();
  if (img.empty() || img.rows < 7 || img.cols < 7)
    return;
  if (img.type() != CV_8UC1) {
    cv::Mat tmp;
    cv::cvtColor(img, tmp, cv::COLOR_BGR2GRAY);
    img = tmp;
  }

  const int rows = img.rows;
  const int cols = img.cols;
  const int stride = static_cast<int>(img.step);
  const int t = std::max(1, threshold);

  // 16-pixel Bresenham circle of radius 3 (repeated to 25 for branchless wrap-around)
  static const int ox[16] = {0, 1, 2, 3, 3, 3, 2, 1, 0, -1, -2, -3, -3, -3, -2, -1};
  static const int oy[16] = {-3, -3, -2, -1, 0, 1, 2, 3, 3, 3, 2, 1, 0, -1, -2, -3};
  int off[25];
  for (int i = 0; i < 25; ++i) {
    int k = i & 15;
    off[i] = oy[k] * stride + ox[k];
  }

  struct Cand {
    int x, y, score;
  };
  std::vector<Cand> cands;
  cands.reserve(256);

  // Optional score map for 3x3 NMS
  std::vector<uint16_t> score_map;
  if (nonmaxSuppression) {
    score_map.assign(static_cast<size_t>(rows) * cols, 0);
  }

  for (int y = 3; y < rows - 3; ++y) {
    const uint8_t *row_ptr = img.ptr<uint8_t>(y);
    for (int x = 3; x < cols - 3; ++x) {
      const uint8_t *p = row_ptr + x;
      const int c = *p;
      const int hi = c + t;
      const int lo = c - t;

      // Fast 4-point cardinal rejection (indices 0, 4, 8, 12)
      const int p0 = p[off[0]];
      const int p8 = p[off[8]];
      int b0 = (p0 > hi) + (p8 > hi);
      int d0 = (p0 < lo) + (p8 < lo);
      if (b0 == 0 && d0 == 0)
        continue;

      const int p4 = p[off[4]];
      const int p12 = p[off[12]];
      int b4 = b0 + (p4 > hi) + (p12 > hi);
      int d4 = d0 + (p4 < lo) + (p12 < lo);
      if (b4 < 3 && d4 < 3)
        continue;

      // Full 9-contiguous check
      bool is_corner = false;
      int score = 0;
      if (b4 >= 3) {
        int run = 0;
        for (int k = 0; k < 25; ++k) {
          int diff = p[off[k]] - c;
          if (diff > t) {
            if (++run >= 9) {
              is_corner = true;
              break;
            }
          } else {
            run = 0;
          }
        }
        if (is_corner) {
          for (int k = 0; k < 16; ++k) {
            int diff = p[off[k]] - c;
            if (diff > t)
              score += diff;
          }
        }
      }
      if (!is_corner && d4 >= 3) {
        int run = 0;
        for (int k = 0; k < 25; ++k) {
          int diff = c - p[off[k]];
          if (diff > t) {
            if (++run >= 9) {
              is_corner = true;
              break;
            }
          } else {
            run = 0;
          }
        }
        if (is_corner) {
          for (int k = 0; k < 16; ++k) {
            int diff = c - p[off[k]];
            if (diff > t)
              score += diff;
          }
        }
      }

      if (is_corner) {
        uint16_t sc = static_cast<uint16_t>(std::min(65535, std::max(1, score)));
        cands.push_back({x, y, sc});
        if (nonmaxSuppression) {
          score_map[static_cast<size_t>(y) * cols + x] = sc;
        }
      }
    }
  }

  keypoints.reserve(cands.size());
  if (nonmaxSuppression) {
    for (const auto &c : cands) {
      const int s = c.score;
      const size_t idx = static_cast<size_t>(c.y) * cols + c.x;
      if (s < score_map[idx - cols - 1] || s < score_map[idx - cols] || s < score_map[idx - cols + 1] ||
          s < score_map[idx - 1] || s <= score_map[idx + 1] ||
          s <= score_map[idx + cols - 1] || s <= score_map[idx + cols] || s <= score_map[idx + cols + 1]) {
        continue;
      }
      cv::KeyPoint kp(static_cast<float>(c.x), static_cast<float>(c.y), 7.0f);
      kp.response = static_cast<float>(s);
      keypoints.push_back(kp);
    }
  } else {
    for (const auto &c : cands) {
      cv::KeyPoint kp(static_cast<float>(c.x), static_cast<float>(c.y), 7.0f);
      kp.response = static_cast<float>(c.score);
      keypoints.push_back(kp);
    }
  }
}

class ORB {
public:
  static Ptr<ORB> create(int = 500) { return Ptr<ORB>(); }
};

class DescriptorMatcher {
public:
  static Ptr<DescriptorMatcher> create(const String &) { return Ptr<DescriptorMatcher>(); }
};

} // namespace cv
