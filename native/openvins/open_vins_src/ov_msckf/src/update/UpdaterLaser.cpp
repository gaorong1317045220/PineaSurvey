/*
 * Tightly-Coupled 1D Laser Rangefinder EKF Updater for OpenVINS (PineCam + L1-40).
 */

#include "UpdaterLaser.h"

#include "UpdaterHelper.h"
#include "cam/CamBase.h"
#include "feat/Feature.h"
#include "feat/FeatureDatabase.h"
#include "state/State.h"
#include "state/StateHelper.h"
#include "types/Landmark.h"
#include "types/LandmarkRepresentation.h"
#include "types/PoseJPL.h"
#include "utils/colors.h"
#include "utils/print.h"
#include "utils/quat_ops.h"

#include <algorithm>
#include <boost/math/distributions/chi_squared.hpp>
#include <cmath>
#include <vector>

using namespace ov_core;
using namespace ov_type;
using namespace ov_msckf;

UpdaterLaser::UpdaterLaser(const UpdaterLaserOptions &options) : _opt(options) {
  if (_opt.u_c.norm() > 1e-6) {
    _opt.u_c.normalize();
  }
  for (int i = 1; i < 100; i++) {
    boost::math::chi_squared dist(i);
    _chi2_table[i] = boost::math::quantile(dist, 0.95);
  }
  if (_opt.enabled) {
    PRINT_INFO(GREEN "[LASER-VIO]: Tightly-coupled UpdaterLaser ENABLED (r=%.0fpx, sigma_z=%.3f+%.2f*z, chi2x=%.1f)\n" RESET,
               _opt.radius_px, _opt.sigma_z_base, _opt.sigma_z_frac, _opt.chi2_multiplier);
  }
}

UpdaterLaser::~UpdaterLaser() {
  if (_opt.enabled) {
    double mean_dz = (_cnt_slam_ok > 0) ? (_sum_abs_dz / _cnt_slam_ok) : 0.0;
    PRINT_INFO(GREEN "[LASER-VIO]: Summary: SLAM_updates=%d (rej=%d, mean|dz|=%.3fm) | KLT_anchor_updates=%d (rej=%d) | frozen_skip=%d | stall_skip=%d\n" RESET,
               _cnt_slam_ok, _cnt_slam_rej, mean_dz, _cnt_klt_ok, _cnt_klt_rej, _cnt_frozen, _cnt_stall_skip);
  }
}

void UpdaterLaser::feed_measurement(double timestamp, double dist_m) {
  if (!_opt.enabled)
    return;
  std::lock_guard<std::mutex> lck(_mtx);

  // Measure inter-packet UART arrival interval BEFORE filtering
  double dt_rx = (_prev_rx_t > 0.0) ? (timestamp - _prev_rx_t) : -1.0;
  _prev_rx_t = timestamp;

  // Reject L1-40 firmware repeat-freeze readings (exact same mm repeated >= 2 times)
  if (_prev_fed_dist > 0.0 && std::abs(dist_m - _prev_fed_dist) < 0.0006) {
    _repeat_run++;
  } else {
    _repeat_run = 0;
  }
  _prev_fed_dist = dist_m;
  if (_repeat_run >= 2) {
    _cnt_frozen++;
    return;
  }
  if (dist_m < _opt.min_dist_m || dist_m > _opt.max_dist_m)
    return;

  // Skip first sample or elongated/self-calibration stalls (> 100ms) where optical midpoint is uncertain
  if (dt_rx <= 0.0 || dt_rx > 0.100) {
    if (dt_rx > 0.100)
      _cnt_stall_skip++;
    return;
  }

  // Dynamic half-period midpoint back-dating (e.g. ~22ms for 44ms fast cadence, clamped to [10ms, 45ms])
  double half_dt = 0.5 * std::max(0.020, std::min(0.090, dt_rx));
  double t_opt = timestamp - half_dt;
  _meas_buf.push_back({t_opt, dist_m});
}

bool UpdaterLaser::lookup_measurement(double cam_timestamp, double &dist_out) {
  std::lock_guard<std::mutex> lck(_mtx);
  if (_meas_buf.empty())
    return false;
  // Prune old measurements > 1.0s behind cam_timestamp
  while (_meas_buf.size() > 2 && _meas_buf.front().timestamp < cam_timestamp - 1.0) {
    _meas_buf.pop_front();
  }
  // Find nearest measurement within max_dt_s
  double best_dt = 1e9;
  double best_d = -1.0;
  for (const auto &m : _meas_buf) {
    double dt = std::abs(m.timestamp - cam_timestamp);
    if (dt < best_dt) {
      best_dt = dt;
      best_d = m.dist_m;
    }
    if (m.timestamp > cam_timestamp + _opt.max_dt_s)
      break;
  }
  if (best_dt <= _opt.max_dt_s && best_d > 0.0) {
    dist_out = best_d;
    return true;
  }
  return false;
}

bool UpdaterLaser::update(std::shared_ptr<State> state, std::shared_ptr<ov_core::FeatureDatabase> feat_db, double cam_timestamp) {
  if (!_opt.enabled || state == nullptr || feat_db == nullptr)
    return false;
  if (state->_clones_IMU.find(cam_timestamp) == state->_clones_IMU.end())
    return false;
  if (state->_calib_IMUtoCAM.find(0) == state->_calib_IMUtoCAM.end())
    return false;
  if (state->_cam_intrinsics_cameras.find(0) == state->_cam_intrinsics_cameras.end())
    return false;

  // Throttle updates slightly so consecutive 30Hz frames don't over-tighten covariance
  if (_last_update_t > 0.0 && (cam_timestamp - _last_update_t) < _opt.min_update_dt)
    return false;

  double dist_m = 0.0;
  if (!lookup_measurement(cam_timestamp, dist_m))
    return false;

  // Project calibrated 3D laser spot in cam0 frame onto distorted pixel coordinates
  Eigen::Vector3d p_LinC = _opt.p0_c + dist_m * _opt.u_c;
  double z_laser = p_LinC(2);
  if (z_laser < 0.25)
    return false;
  Eigen::Vector2d uv_norm(p_LinC(0) / z_laser, p_LinC(1) / z_laser);
  Eigen::Vector2d uv_laser = state->_cam_intrinsics_cameras.at(0)->distort_d(uv_norm);

  std::unordered_map<size_t, bool> used_featids;
  bool did_slam = update_slam_landmarks(state, feat_db, cam_timestamp, z_laser, uv_laser, used_featids);
  bool did_klt = update_klt_anchored_features(state, feat_db, cam_timestamp, z_laser, uv_laser, used_featids);

  if (did_slam || did_klt) {
    _last_update_t = cam_timestamp;
  }

  if (_last_log_t < 0.0 || (cam_timestamp - _last_log_t) >= 8.0) {
    _last_log_t = cam_timestamp;
    PRINT_INFO(CYAN "[LASER-VIO]: t=%.1fs d=%.2fm | SLAM_ok=%d(rej=%d) KLT_ok=%d(rej=%d)\n" RESET,
               cam_timestamp, dist_m, _cnt_slam_ok, _cnt_slam_rej, _cnt_klt_ok, _cnt_klt_rej);
  }
  return (did_slam || did_klt);
}

bool UpdaterLaser::update_slam_landmarks(std::shared_ptr<State> state, std::shared_ptr<ov_core::FeatureDatabase> feat_db,
                                         double cam_timestamp, double z_laser, const Eigen::Vector2d &uv_laser,
                                         std::unordered_map<size_t, bool> &used_featids) {
  if (state->_features_SLAM.empty())
    return false;

  std::shared_ptr<PoseJPL> clone_k = state->_clones_IMU.at(cam_timestamp);
  std::shared_ptr<PoseJPL> calib_0 = state->_calib_IMUtoCAM.at(0);

  struct Cand {
    double px_dist;
    size_t featid;
    std::shared_ptr<Landmark> lm;
  };
  std::vector<Cand> cands;

  for (const auto &kv : state->_features_SLAM) {
    const auto &lm = kv.second;
    if (lm == nullptr || lm->should_marg)
      continue;
    std::shared_ptr<Feature> feat = feat_db->get_feature(lm->_featid);
    if (feat == nullptr || feat->timestamps.find(0) == feat->timestamps.end())
      continue;
    const auto &ts = feat->timestamps.at(0);
    const auto &uvs = feat->uvs.at(0);
    // Find observation at current cam_timestamp
    int obs_idx = -1;
    for (int i = (int)ts.size() - 1; i >= 0; i--) {
      if (std::abs(ts[i] - cam_timestamp) < 1e-6) {
        obs_idx = i;
        break;
      }
    }
    if (obs_idx < 0)
      continue;
    Eigen::Vector2d uv_obs(uvs[obs_idx](0), uvs[obs_idx](1));
    double px_dist = (uv_obs - uv_laser).norm();
    if (px_dist <= _opt.radius_px) {
      cands.push_back({px_dist, lm->_featid, lm});
    }
  }
  if (cands.empty())
    return false;

  std::sort(cands.begin(), cands.end(), [](const Cand &a, const Cand &b) { return a.px_dist < b.px_dist; });
  bool any_updated = false;
  int applied = 0;

  for (const auto &cd : cands) {
    if (applied >= 2)
      break;
    // Per-landmark cooldown (0.20s)
    auto it_cd = _last_feat_update_t.find(cd.featid);
    if (it_cd != _last_feat_update_t.end() && (cam_timestamp - it_cd->second) < 0.20)
      continue;

    const auto &lm = cd.lm;
    // Build UpdaterHelperFeature so we can reuse OpenVINS's exact representation Jacobian
    UpdaterHelper::UpdaterHelperFeature uhf;
    uhf.featid = lm->_featid;
    uhf.feat_representation = lm->_feat_representation;
    uhf.anchor_cam_id = lm->_anchor_cam_id;
    uhf.anchor_clone_timestamp = lm->_anchor_clone_timestamp;

    if (LandmarkRepresentation::is_relative_representation(lm->_feat_representation)) {
      if (state->_clones_IMU.find(lm->_anchor_clone_timestamp) == state->_clones_IMU.end())
        continue;
      uhf.p_FinA = lm->get_xyz(false);
      uhf.p_FinA_fej = lm->get_xyz(true);
      Eigen::Matrix3d R_ItoC_a = state->_calib_IMUtoCAM.at(lm->_anchor_cam_id)->Rot();
      Eigen::Vector3d p_IinC_a = state->_calib_IMUtoCAM.at(lm->_anchor_cam_id)->pos();
      Eigen::Matrix3d R_GtoIa = state->_clones_IMU.at(lm->_anchor_clone_timestamp)->Rot();
      Eigen::Vector3d p_IainG = state->_clones_IMU.at(lm->_anchor_clone_timestamp)->pos();
      uhf.p_FinG = R_GtoIa.transpose() * R_ItoC_a.transpose() * (uhf.p_FinA - p_IinC_a) + p_IainG;
      uhf.p_FinG_fej = uhf.p_FinG;
    } else {
      uhf.p_FinG = lm->get_xyz(false);
      uhf.p_FinG_fej = lm->get_xyz(true);
    }

    Eigen::Matrix3d R_ItoC = calib_0->Rot();
    Eigen::Vector3d p_IinC = calib_0->pos();
    Eigen::Matrix3d R_GtoIk = clone_k->Rot();
    Eigen::Vector3d p_IkinG = clone_k->pos();

    Eigen::Vector3d p_FinIk = R_GtoIk * (uhf.p_FinG - p_IkinG);
    Eigen::Vector3d p_FinCk = R_ItoC * p_FinIk + p_IinC;
    double z_hat = p_FinCk(2);
    if (z_hat < 0.25 || z_hat > 20.0)
      continue;

    double res_z = z_laser - z_hat;
    // Reject obvious gross depth discontinuities (e.g. foreground shelf vs background wall)
    if (std::abs(res_z) > std::max(0.65, 0.30 * z_laser)) {
      _cnt_slam_rej++;
      continue;
    }

    // FEJ linearization for Jacobian
    Eigen::Matrix3d R_GtoIk_j = state->_options.do_fej ? clone_k->Rot_fej() : R_GtoIk;
    Eigen::Vector3d p_IkinG_j = state->_options.do_fej ? clone_k->pos_fej() : p_IkinG;
    Eigen::Vector3d p_FinIk_j = R_GtoIk_j * (uhf.p_FinG_fej - p_IkinG_j);

    Eigen::MatrixXd dpfg_dlambda;
    std::vector<Eigen::MatrixXd> dpfg_dx;
    std::vector<std::shared_ptr<Type>> dpfg_dx_order;
    UpdaterHelper::get_feature_jacobian_representation(state, uhf, dpfg_dlambda, dpfg_dx, dpfg_dx_order);

    // Row vector dz / dp_FinG = e3^T * R_ItoC * R_GtoIk
    Eigen::RowVector3d dz_dpfc(0.0, 0.0, 1.0);
    Eigen::RowVector3d dz_dpfg = dz_dpfc * R_ItoC * R_GtoIk_j;

    // Collect unique state variables in H_order
    std::vector<std::shared_ptr<Type>> H_order;
    std::unordered_map<std::shared_ptr<Type>, int> map_hx;
    int total_hx = 0;
    auto add_var = [&](std::shared_ptr<Type> var) {
      if (map_hx.find(var) == map_hx.end()) {
        map_hx[var] = total_hx;
        H_order.push_back(var);
        total_hx += var->size();
      }
    };
    add_var(lm);
    add_var(clone_k);
    for (const auto &v : dpfg_dx_order)
      add_var(v);

    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(1, total_hx);
    // Landmark Jacobian
    H.block(0, map_hx[lm], 1, lm->size()).noalias() += dz_dpfg * dpfg_dlambda;
    // Extra representation Jacobians (e.g. anchor clone & calib) — decouple rotation columns (0..2)
    // so oblique-wall depth offsets never corrupt IMU gyro yaw!
    for (size_t i = 0; i < dpfg_dx_order.size(); i++) {
      auto v = dpfg_dx_order[i];
      Eigen::MatrixXd J_v = dz_dpfg * dpfg_dx[i];
      if (v->size() == 6) {
        J_v.block(0, 0, 1, 3).setZero();
      }
      H.block(0, map_hx[v], 1, v->size()).noalias() += J_v;
    }
    // Current camera clone Jacobian: rotation decoupled (0..2 = 0), constrain translation/scale/Z only!
    Eigen::Matrix<double, 1, 6> H_clone_k = Eigen::Matrix<double, 1, 6>::Zero();
    H_clone_k.block(0, 3, 1, 3).noalias() = -dz_dpfg;
    H.block(0, map_hx[clone_k], 1, 6) += H_clone_k;

    // Adaptive depth noise variance (accounts for pixel offset on slightly oblique walls)
    double off_frac = cd.px_dist / std::max(_opt.radius_px, 1.0);
    double sigma_z = std::sqrt(_opt.sigma_z_base * _opt.sigma_z_base +
                               std::pow(_opt.sigma_z_frac * z_laser * (0.5 + 0.8 * off_frac), 2));
    Eigen::MatrixXd R = Eigen::MatrixXd::Constant(1, 1, sigma_z * sigma_z);
    Eigen::VectorXd res(1);
    res(0) = res_z;

    // Mahalanobis chi-squared gate (1 DoF)
    Eigen::MatrixXd P_marg = StateHelper::get_marginal_covariance(state, H_order);
    double S = (H * P_marg * H.transpose())(0, 0) + R(0, 0);
    if (S <= 1e-12)
      continue;
    double chi2 = (res_z * res_z) / S;
    if (chi2 > _opt.chi2_multiplier * _chi2_table[1]) {
      _cnt_slam_rej++;
      continue;
    }

    StateHelper::EKFUpdate(state, H_order, H, res, R);
    _cnt_slam_ok++;
    _sum_abs_dz += std::abs(res_z);
    _last_feat_update_t[cd.featid] = cam_timestamp;
    used_featids[cd.featid] = true;
    any_updated = true;
    applied++;
  }
  return any_updated;
}

bool UpdaterLaser::update_klt_anchored_features(std::shared_ptr<State> state, std::shared_ptr<ov_core::FeatureDatabase> feat_db,
                                                double cam_timestamp, double z_laser, const Eigen::Vector2d &uv_laser,
                                                const std::unordered_map<size_t, bool> &used_featids) {
  if (state->_clones_IMU.size() < 4)
    return false;

  std::shared_ptr<PoseJPL> clone_k = state->_clones_IMU.at(cam_timestamp);
  std::shared_ptr<PoseJPL> calib_0 = state->_calib_IMUtoCAM.at(0);
  Eigen::Matrix3d R_ItoC = calib_0->Rot();
  Eigen::Vector3d p_IinC = calib_0->pos();

  // Focal length for converting pixel sigma to normalized-plane sigma
  Eigen::VectorXd cam_v = state->_cam_intrinsics.at(0)->value();
  double focal = 0.5 * (cam_v(0) + cam_v(1));
  if (focal < 50.0)
    focal = 515.0;
  double sigma_n = _opt.sigma_px / focal;

  // Query all active KLT features observed at cam_timestamp
  std::vector<std::shared_ptr<Feature>> active = feat_db->features_containing(cam_timestamp, false, true);
  struct KltCand {
    double px_dist;
    std::shared_ptr<Feature> feat;
    int idx_k;
  };
  std::vector<KltCand> cands;
  for (const auto &f : active) {
    if (f == nullptr || f->to_delete)
      continue;
    if (used_featids.find(f->featid) != used_featids.end())
      continue;
    if (state->_features_SLAM.find(f->featid) != state->_features_SLAM.end())
      continue;
    auto it_t = f->timestamps.find(0);
    if (it_t == f->timestamps.end() || it_t->second.size() < 4)
      continue;
    const auto &ts = it_t->second;
    const auto &uvs = f->uvs.at(0);
    int idx_k = -1;
    for (int i = (int)ts.size() - 1; i >= 0; i--) {
      if (std::abs(ts[i] - cam_timestamp) < 1e-6) {
        idx_k = i;
        break;
      }
    }
    if (idx_k < 0)
      continue;
    Eigen::Vector2d uv_k(uvs[idx_k](0), uvs[idx_k](1));
    double px_dist = (uv_k - uv_laser).norm();
    if (px_dist <= _opt.radius_px) {
      cands.push_back({px_dist, f, idx_k});
    }
  }
  if (cands.empty())
    return false;

  std::sort(cands.begin(), cands.end(), [](const KltCand &a, const KltCand &b) { return a.px_dist < b.px_dist; });
  bool any_updated = false;
  int applied = 0;

  for (const auto &cd : cands) {
    if (applied >= 2)
      break;
    auto it_cd = _last_feat_update_t.find(cd.feat->featid);
    if (it_cd != _last_feat_update_t.end() && (cam_timestamp - it_cd->second) < 0.25)
      continue;

    const auto &ts = cd.feat->timestamps.at(0);
    const auto &uvns = cd.feat->uvs_norm.at(0);
    Eigen::Vector3d b_k(uvns[cd.idx_k](0), uvns[cd.idx_k](1), 1.0);
    Eigen::Vector3d p_FinCk = z_laser * b_k;

    Eigen::Matrix3d R_GtoIk = clone_k->Rot();
    Eigen::Vector3d p_IkinG = clone_k->pos();
    Eigen::Vector3d p_FinIk = R_ItoC.transpose() * (p_FinCk - p_IinC);
    Eigen::Vector3d p_FinG = R_GtoIk.transpose() * p_FinIk + p_IkinG;

    Eigen::Matrix3d R_GtoIk_j = state->_options.do_fej ? clone_k->Rot_fej() : R_GtoIk;
    Eigen::Vector3d p_FinG_j = state->_options.do_fej ? (R_GtoIk_j.transpose() * p_FinIk + clone_k->pos_fej()) : p_FinG;

    // Collect valid earlier clone observations with sufficient baseline to observe metric scale
    struct ObsJ {
      double tj;
      std::shared_ptr<PoseJPL> clone_j;
      Eigen::Vector2d z_j;
    };
    std::vector<ObsJ> obs_list;
    for (int i = 0; i < (int)ts.size(); i++) {
      if (i == cd.idx_k)
        continue;
      double tj = ts[i];
      if (tj >= cam_timestamp - 1e-4)
        continue;
      auto it_cl = state->_clones_IMU.find(tj);
      if (it_cl == state->_clones_IMU.end())
        continue;
      double base = (p_IkinG - it_cl->second->pos()).norm();
      if (base < _opt.min_baseline_m)
        continue;
      obs_list.push_back({tj, it_cl->second, Eigen::Vector2d(uvns[i](0), uvns[i](1))});
    }
    if (obs_list.size() < 2)
      continue;

    // Keep up to 4 well-spaced historical clones (oldest + evenly spaced) to keep H compact
    if (obs_list.size() > 4) {
      std::vector<ObsJ> sub;
      for (int s = 0; s < 4; s++) {
        size_t idx = (size_t)std::round((double)s * (obs_list.size() - 1) / 3.0);
        sub.push_back(obs_list[idx]);
      }
      obs_list = sub;
    }

    int M = (int)obs_list.size();
    std::vector<std::shared_ptr<Type>> H_order;
    std::unordered_map<std::shared_ptr<Type>, int> map_hx;
    int total_hx = 0;
    auto add_var = [&](std::shared_ptr<Type> v) {
      if (map_hx.find(v) == map_hx.end()) {
        map_hx[v] = total_hx;
        H_order.push_back(v);
        total_hx += v->size();
      }
    };
    add_var(clone_k);
    for (const auto &ob : obs_list)
      add_var(ob.clone_j);

    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(2 * M, total_hx);
    Eigen::VectorXd res = Eigen::VectorXd::Zero(2 * M);
    Eigen::MatrixXd R = Eigen::MatrixXd::Zero(2 * M, 2 * M);

    double off_frac = cd.px_dist / std::max(_opt.radius_px, 1.0);
    double sigma_z = std::sqrt(_opt.sigma_z_base * _opt.sigma_z_base +
                               std::pow(_opt.sigma_z_frac * z_laser * (0.55 + 0.8 * off_frac), 2));

    bool geom_ok = true;
    for (int m = 0; m < M; m++) {
      const auto &ob = obs_list[m];
      Eigen::Matrix3d R_GtoIj = ob.clone_j->Rot();
      Eigen::Vector3d p_IjinG = ob.clone_j->pos();

      Eigen::Vector3d p_FinIj = R_GtoIj * (p_FinG - p_IjinG);
      Eigen::Vector3d p_FinCj = R_ItoC * p_FinIj + p_IinC;
      if (p_FinCj(2) < 0.25 || p_FinCj(2) > 20.0) {
        geom_ok = false;
        break;
      }
      Eigen::Vector2d z_hat(p_FinCj(0) / p_FinCj(2), p_FinCj(1) / p_FinCj(2));
      Eigen::Vector2d r_m = ob.z_j - z_hat;
      // Reject gross reprojection outliers (> 25 px) before EKF update
      if (r_m.norm() * focal > 25.0) {
        geom_ok = false;
        break;
      }
      res.segment<2>(2 * m) = r_m;

      // Jacobians at FEJ poses
      Eigen::Matrix3d R_GtoIj_j = state->_options.do_fej ? ob.clone_j->Rot_fej() : R_GtoIj;
      Eigen::Vector3d p_IjinG_j = state->_options.do_fej ? ob.clone_j->pos_fej() : p_IjinG;
      Eigen::Vector3d p_FinIj_j = R_GtoIj_j * (p_FinG_j - p_IjinG_j);
      Eigen::Vector3d p_FinCj_j = R_ItoC * p_FinIj_j + p_IinC;
      double zj = p_FinCj_j(2);
      if (zj < 0.25) {
        geom_ok = false;
        break;
      }

      Eigen::Matrix<double, 2, 3> J_proj;
      J_proj << 1.0 / zj, 0.0, -p_FinCj_j(0) / (zj * zj),
                0.0, 1.0 / zj, -p_FinCj_j(1) / (zj * zj);

      Eigen::Matrix3d R_GtoCj = R_ItoC * R_GtoIj_j;
      // Rotation-decoupled Jacobians: constrain ONLY metric translation/scale between clone_j and clone_k,
      // preserving IMU gyroscope yaw stability (< 0.5 deg) against oblique-wall depth offsets!
      Eigen::Matrix<double, 3, 6> dp_dclonej = Eigen::Matrix<double, 3, 6>::Zero();
      dp_dclonej.block<3, 3>(0, 3) = -R_GtoCj;
      Eigen::Matrix<double, 3, 6> dp_dclonek = Eigen::Matrix<double, 3, 6>::Zero();
      dp_dclonek.block<3, 3>(0, 3) = R_GtoCj;

      H.block<2, 6>(2 * m, map_hx[ob.clone_j]).noalias() += J_proj * dp_dclonej;
      H.block<2, 6>(2 * m, map_hx[clone_k]).noalias() += J_proj * dp_dclonek;

      // Exact covariance propagation: pixel noise (anchor + j) + laser depth uncertainty along epipolar line
      Eigen::Vector2d J_z = J_proj * (R_GtoCj * R_GtoIk_j.transpose() * R_ItoC.transpose() * b_k);
      Eigen::Matrix2d R_m = (2.0 * sigma_n * sigma_n) * Eigen::Matrix2d::Identity() + (sigma_z * sigma_z) * (J_z * J_z.transpose());
      R.block<2, 2>(2 * m, 2 * m) = R_m;
    }
    if (!geom_ok) {
      _cnt_klt_rej++;
      continue;
    }

    // Full stacked 2M-DoF Mahalanobis chi-squared gate
    Eigen::MatrixXd P_marg = StateHelper::get_marginal_covariance(state, H_order);
    Eigen::MatrixXd S = H * P_marg * H.transpose() + R;
    double chi2 = res.dot(S.ldlt().solve(res));
    int dof = std::min(2 * M, 99);
    if (!std::isfinite(chi2) || chi2 > _opt.chi2_multiplier * _chi2_table[dof]) {
      _cnt_klt_rej++;
      continue;
    }

    StateHelper::EKFUpdate(state, H_order, H, res, R);
    _cnt_klt_ok++;
    _last_feat_update_t[cd.feat->featid] = cam_timestamp;
    any_updated = true;
    applied++;
  }
  return any_updated;
}
