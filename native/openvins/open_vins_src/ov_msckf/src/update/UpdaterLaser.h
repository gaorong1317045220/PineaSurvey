/*
 * Tightly-Coupled 1D Laser Rangefinder EKF Updater for OpenVINS (PineCam + L1-40).
 *
 * Treats the wall patch hit by the calibrated L1-40 laser beam as a metric-depth 3D feature:
 *   Path A: Direct metric depth EKF update on persistent SLAM landmarks near the laser spot.
 *   Path B: Laser-anchored KLT feature sliding-window reprojection update (constraining
 *           metric translation scale across cloned poses with exact propagated depth noise).
 */

#ifndef OV_MSCKF_UPDATER_LASER_H
#define OV_MSCKF_UPDATER_LASER_H

#include <Eigen/Eigen>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <unordered_map>

namespace ov_core {
class FeatureDatabase;
} // namespace ov_core

namespace ov_msckf {

class State;

struct UpdaterLaserOptions {
  bool enabled = false;
  /// Calibrated laser ray origin in cam0 frame [m]
  Eigen::Vector3d p0_c = Eigen::Vector3d(-0.012474, -0.022575, 0.049718);
  /// Calibrated unit laser ray direction in cam0 frame
  Eigen::Vector3d u_c = Eigen::Vector3d(0.043408, -0.053497, 0.997624);
  /// Maximum pixel radius around projected laser spot to associate features [px]
  double radius_px = 55.0;
  /// Base depth noise std [m] (combined with range- and offset-proportional wall-tilt uncertainty)
  double sigma_z_base = 0.04;
  /// Fractional depth uncertainty due to oblique wall angle over local patch
  double sigma_z_frac = 0.04;
  /// Pixel noise std for KLT reprojection [px]
  double sigma_px = 2.0;
  /// Chi-squared gating multiplier
  double chi2_multiplier = 3.0;
  /// Valid laser distance bounds [m]
  double min_dist_m = 0.35;
  double max_dist_m = 9.5;
  /// Maximum timestamp difference between laser and camera frame [s]
  double max_dt_s = 0.045;
  /// Minimum interval between laser EKF updates [s] (prevents correlated overconfidence)
  double min_update_dt = 0.10;
  /// Minimum lateral/3D baseline [m] for Path B KLT sliding-window scale update
  double min_baseline_m = 0.10;
};

class UpdaterLaser {
public:
  struct LaserMeas {
    double timestamp;
    double dist_m;
  };

  explicit UpdaterLaser(const UpdaterLaserOptions &options);
  ~UpdaterLaser();

  /// Queue a time-aligned laser measurement (in camera/bag clock frame [s], distance [m])
  void feed_measurement(double timestamp, double dist_m);

  /// Perform tightly-coupled laser-feature EKF update at state->_timestamp. Returns true if state updated.
  bool update(std::shared_ptr<State> state, std::shared_ptr<ov_core::FeatureDatabase> feat_db, double cam_timestamp);

private:
  bool lookup_measurement(double cam_timestamp, double &dist_out);

  bool update_slam_landmarks(std::shared_ptr<State> state, std::shared_ptr<ov_core::FeatureDatabase> feat_db,
                             double cam_timestamp, double z_laser, const Eigen::Vector2d &uv_laser,
                             std::unordered_map<size_t, bool> &used_featids);

  bool update_klt_anchored_features(std::shared_ptr<State> state, std::shared_ptr<ov_core::FeatureDatabase> feat_db,
                                    double cam_timestamp, double z_laser, const Eigen::Vector2d &uv_laser,
                                    const std::unordered_map<size_t, bool> &used_featids);

  UpdaterLaserOptions _opt;
  std::mutex _mtx;
  std::deque<LaserMeas> _meas_buf;
  double _prev_rx_t = -1.0;
  double _prev_fed_dist = -1.0;
  int _repeat_run = 0;

  std::map<int, double> _chi2_table;
  double _last_update_t = -1.0;
  double _last_log_t = -1.0;
  std::unordered_map<size_t, double> _last_feat_update_t;

  // Diagnostic counters
  int _cnt_slam_ok = 0;
  int _cnt_slam_rej = 0;
  int _cnt_klt_ok = 0;
  int _cnt_klt_rej = 0;
  int _cnt_frozen = 0;
  int _cnt_stall_skip = 0;
  double _sum_abs_dz = 0.0;
};

} // namespace ov_msckf

#endif // OV_MSCKF_UPDATER_LASER_H
