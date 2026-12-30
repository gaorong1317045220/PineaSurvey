#pragma once
// Minimal header-only shim for MaixCAM2 OpenCV 4.11 (which omits calib3d).
// Provides exact radtan undistortPoints, fisheye::undistortPoints, and Eigen normalized 8-point RANSAC findFundamentalMat.

#include <Eigen/Dense>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <opencv2/core.hpp>
#include <vector>

namespace cv {

enum { FM_RANSAC = 8 };

inline void undistortPoints(InputArray src_, OutputArray dst_, InputArray cameraMatrix_, InputArray distCoeffs_) {
  cv::Mat src = src_.getMat();
  cv::Mat K = cameraMatrix_.getMat();
  cv::Mat D = distCoeffs_.getMat();

  cv::Mat K64, D64;
  K.convertTo(K64, CV_64F);
  D.convertTo(D64, CV_64F);

  double fx = K64.at<double>(0, 0), fy = K64.at<double>(1, 1);
  double cx = K64.at<double>(0, 2), cy = K64.at<double>(1, 2);
  double k1 = D64.total() > 0 ? D64.at<double>(0) : 0.0;
  double k2 = D64.total() > 1 ? D64.at<double>(1) : 0.0;
  double p1 = D64.total() > 2 ? D64.at<double>(2) : 0.0;
  double p2 = D64.total() > 3 ? D64.at<double>(3) : 0.0;
  double k3 = D64.total() > 4 ? D64.at<double>(4) : 0.0;

  cv::Mat out = src.clone();
  int n = out.rows * out.cols;
  if (out.type() == CV_32FC2) {
    cv::Vec2f *ptr = out.ptr<cv::Vec2f>();
    for (int i = 0; i < n; ++i) {
      double x0 = (ptr[i][0] - cx) / fx;
      double y0 = (ptr[i][1] - cy) / fy;
      double x = x0, y = y0;
      for (int it = 0; it < 6; ++it) {
        double r2 = x * x + y * y;
        double icdist = 1.0 / (1.0 + ((k3 * r2 + k2) * r2 + k1) * r2);
        double dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        double dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        x = (x0 - dx) * icdist;
        y = (y0 - dy) * icdist;
      }
      ptr[i][0] = static_cast<float>(x);
      ptr[i][1] = static_cast<float>(y);
    }
  } else if (out.type() == CV_64FC2) {
    cv::Vec2d *ptr = out.ptr<cv::Vec2d>();
    for (int i = 0; i < n; ++i) {
      double x0 = (ptr[i][0] - cx) / fx;
      double y0 = (ptr[i][1] - cy) / fy;
      double x = x0, y = y0;
      for (int it = 0; it < 6; ++it) {
        double r2 = x * x + y * y;
        double icdist = 1.0 / (1.0 + ((k3 * r2 + k2) * r2 + k1) * r2);
        double dx = 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
        double dy = p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
        x = (x0 - dx) * icdist;
        y = (y0 - dy) * icdist;
      }
      ptr[i][0] = x;
      ptr[i][1] = y;
    }
  }
  out.copyTo(dst_);
}

namespace fisheye {
inline void undistortPoints(InputArray src_, OutputArray dst_, InputArray cameraMatrix_, InputArray distCoeffs_) {
  // Equidistant fisheye undistortion (for completeness; PineCam uses radtan)
  cv::Mat src = src_.getMat();
  cv::Mat K64, D64;
  cameraMatrix_.getMat().convertTo(K64, CV_64F);
  distCoeffs_.getMat().convertTo(D64, CV_64F);
  double fx = K64.at<double>(0, 0), fy = K64.at<double>(1, 1);
  double cx = K64.at<double>(0, 2), cy = K64.at<double>(1, 2);
  double k1 = D64.total() > 0 ? D64.at<double>(0) : 0.0;
  double k2 = D64.total() > 1 ? D64.at<double>(1) : 0.0;
  double k3 = D64.total() > 2 ? D64.at<double>(2) : 0.0;
  double k4 = D64.total() > 3 ? D64.at<double>(3) : 0.0;
  cv::Mat out = src.clone();
  int n = out.rows * out.cols;
  if (out.type() == CV_32FC2) {
    cv::Vec2f *ptr = out.ptr<cv::Vec2f>();
    for (int i = 0; i < n; ++i) {
      double x = (ptr[i][0] - cx) / fx;
      double y = (ptr[i][1] - cy) / fy;
      double rd = std::hypot(x, y);
      double scale = 1.0;
      if (rd > 1e-8) {
        double th = rd;
        for (int it = 0; it < 6; ++it) {
          double th2 = th * th;
          double f = th * (1.0 + th2 * (k1 + th2 * (k2 + th2 * (k3 + th2 * k4)))) - rd;
          double df = 1.0 + th2 * (3.0 * k1 + th2 * (5.0 * k2 + th2 * (7.0 * k3 + th2 * 9.0 * k4)));
          th -= f / (df + 1e-12);
        }
        scale = std::tan(th) / rd;
      }
      ptr[i][0] = static_cast<float>(x * scale);
      ptr[i][1] = static_cast<float>(y * scale);
    }
  }
  out.copyTo(dst_);
}
} // namespace fisheye

inline cv::Mat findFundamentalMat(const std::vector<cv::Point2f> &pts1, const std::vector<cv::Point2f> &pts2,
                                  int method, double ransacReprojThreshold, double confidence,
                                  std::vector<uchar> &mask) {
  (void)method;
  (void)confidence;
  size_t n = std::min(pts1.size(), pts2.size());
  mask.assign(n, 1);
  if (n < 8) {
    return cv::Mat::eye(3, 3, CV_64F);
  }

  // Normalized 8-point RANSAC with Sampson distance
  double thresh2 = ransacReprojThreshold * ransacReprojThreshold;
  std::vector<uchar> best_mask(n, 1);
  size_t best_inliers = 0;
  Eigen::Matrix3d best_F = Eigen::Matrix3d::Identity();

  uint64_t rng = 0x9e3779b97f4a7c15ULL ^ (n * 1315423911ULL);
  auto next_rand = [&]() -> size_t {
    rng ^= rng >> 12;
    rng ^= rng << 25;
    rng ^= rng >> 27;
    return static_cast<size_t>((rng * 0x2545F4914F6CDD1DULL) % n);
  };

  int max_iters = 60;
  size_t idx[8];
  Eigen::Matrix<double, 8, 9> A;

  for (int iter = 0; iter < max_iters; ++iter) {
    for (int k = 0; k < 8; ++k) {
      size_t cand = next_rand();
      bool dup = false;
      for (int j = 0; j < k; ++j)
        if (idx[j] == cand)
          dup = true;
      if (dup)
        cand = (cand + k + 1) % n;
      idx[k] = cand;
    }

    // Hartley normalization on 8 points
    double mx1 = 0, my1 = 0, mx2 = 0, my2 = 0;
    for (int k = 0; k < 8; ++k) {
      mx1 += pts1[idx[k]].x;
      my1 += pts1[idx[k]].y;
      mx2 += pts2[idx[k]].x;
      my2 += pts2[idx[k]].y;
    }
    mx1 /= 8.0; my1 /= 8.0; mx2 /= 8.0; my2 /= 8.0;
    double d1 = 0, d2 = 0;
    for (int k = 0; k < 8; ++k) {
      d1 += std::hypot(pts1[idx[k]].x - mx1, pts1[idx[k]].y - my1);
      d2 += std::hypot(pts2[idx[k]].x - mx2, pts2[idx[k]].y - my2);
    }
    double s1 = (d1 > 1e-9) ? (8.0 * std::sqrt(2.0) / d1) : 1.0;
    double s2 = (d2 > 1e-9) ? (8.0 * std::sqrt(2.0) / d2) : 1.0;

    for (int k = 0; k < 8; ++k) {
      double x1 = (pts1[idx[k]].x - mx1) * s1, y1 = (pts1[idx[k]].y - my1) * s1;
      double x2 = (pts2[idx[k]].x - mx2) * s2, y2 = (pts2[idx[k]].y - my2) * s2;
      A(k, 0) = x2 * x1; A(k, 1) = x2 * y1; A(k, 2) = x2;
      A(k, 3) = y2 * x1; A(k, 4) = y2 * y1; A(k, 5) = y2;
      A(k, 6) = x1;      A(k, 7) = y1;      A(k, 8) = 1.0;
    }

    Eigen::JacobiSVD<Eigen::Matrix<double, 8, 9>> svd(A, Eigen::ComputeFullV);
    Eigen::VectorXd f = svd.matrixV().col(8);
    Eigen::Matrix3d Fn;
    Fn << f(0), f(1), f(2), f(3), f(4), f(5), f(6), f(7), f(8);
    Eigen::JacobiSVD<Eigen::Matrix3d> svdF(Fn, Eigen::ComputeFullU | Eigen::ComputeFullV);
    Eigen::Vector3d sv = svdF.singularValues();
    sv(2) = 0.0;
    Fn = svdF.matrixU() * sv.asDiagonal() * svdF.matrixV().transpose();

    Eigen::Matrix3d T1, T2;
    T1 << s1, 0, -s1 * mx1, 0, s1, -s1 * my1, 0, 0, 1;
    T2 << s2, 0, -s2 * mx2, 0, s2, -s2 * my2, 0, 0, 1;
    Eigen::Matrix3d F = T2.transpose() * Fn * T1;

    size_t inl = 0;
    std::vector<uchar> cur_mask(n, 0);
    for (size_t i = 0; i < n; ++i) {
      Eigen::Vector3d p1(pts1[i].x, pts1[i].y, 1.0);
      Eigen::Vector3d p2(pts2[i].x, pts2[i].y, 1.0);
      Eigen::Vector3d Fp1 = F * p1;
      Eigen::Vector3d Ftp2 = F.transpose() * p2;
      double num = p2.dot(Fp1);
      double den = Fp1(0) * Fp1(0) + Fp1(1) * Fp1(1) + Ftp2(0) * Ftp2(0) + Ftp2(1) * Ftp2(1) + 1e-12;
      if ((num * num) / den < thresh2) {
        cur_mask[i] = 1;
        inl++;
      }
    }
    if (inl > best_inliers) {
      best_inliers = inl;
      best_mask.swap(cur_mask);
      best_F = F;
      if (best_inliers > static_cast<size_t>(0.92 * n))
        break;
    }
  }

  mask.swap(best_mask);
  cv::Mat F_out(3, 3, CV_64F);
  for (int r = 0; r < 3; ++r)
    for (int c = 0; c < 3; ++c)
      F_out.at<double>(r, c) = best_F(r, c);
  return F_out;
}

} // namespace cv
