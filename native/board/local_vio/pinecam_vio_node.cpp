// Standalone Zero-ROS PineCam Local VIO Runner (AX630C / aarch64)
// Links directly against OpenVINS ov_msckf_lib (-DENABLE_ROS=OFF).
//
// Modes:
//   1) Replay benchmark on .pvio recording:
//      ./pinecam_vio_node <config.yaml> --pvio <session.pvio> [--out traj.txt] [--cam-stride 1]
//   2) Live streaming pipe (stdin = PVIO packets, stdout = live "POSE ..." lines):
//      ./pinecam_vio_node <config.yaml> --stream [--cam-stride 1]

#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include "core/VioManager.h"
#include "core/VioManagerOptions.h"
#include "state/State.h"
#include "utils/opencv_yaml_parse.h"
#include "utils/print.h"
#include "utils/sensor_data.h"

#pragma pack(push, 1)
struct PktHeader {
  char magic[4];
  uint8_t ptype;
  uint8_t pad[3];
  int64_t ts_ns;
  uint32_t plen;
};

struct ImgHeader {
  uint16_t width;
  uint16_t height;
  uint32_t seq;
  uint32_t exp_us;
  uint32_t gain;
};

struct ImuSample {
  int64_t ts_ns;
  uint32_t hw_ts;
  float ax, ay, az;
  float gx, gy, gz;
};

struct LaserSample {
  int64_t ts_ns;
  int32_t dist_mm;
  int32_t seq;
  uint8_t src;
  uint8_t flags;
  uint16_t quality;
};
#pragma pack(pop)

static constexpr uint8_t PKT_IMU = 1;
static constexpr uint8_t PKT_IMG = 2;
static constexpr uint8_t PKT_META = 3;
static constexpr uint8_t PKT_LASER = 4;
static constexpr uint8_t PKT_IMG_JPEG = 5;

static bool read_exact(FILE *fp, void *dst, size_t n) {
  uint8_t *p = static_cast<uint8_t *>(dst);
  size_t got = 0;
  while (got < n) {
    size_t r = std::fread(p + got, 1, n - got, fp);
    if (r == 0)
      return false;
    got += r;
  }
  return true;
}

static long read_vm_hwm_kb() {
  std::ifstream f("/proc/self/status");
  std::string line;
  while (std::getline(f, line)) {
    if (line.rfind("VmHWM:", 0) == 0) {
      long kb = 0;
      std::sscanf(line.c_str() + 6, "%ld", &kb);
      return kb;
    }
  }
  return -1;
}

int main(int argc, char **argv) {
  if (argc < 3) {
    std::fprintf(stderr,
                 "Usage:\n"
                 "  %s <estimator_config.yaml> --pvio <session.pvio> [--out traj.txt] [--cam-stride N]\n"
                 "  %s <estimator_config.yaml> --stream [--cam-stride N]\n",
                 argv[0], argv[0]);
    return 1;
  }

  std::string config_path = argv[1];
  std::string pvio_path;
  std::string out_path;
  bool stream_mode = false;
  int cam_stride = 1;

  for (int i = 2; i < argc; ++i) {
    std::string a = argv[i];
    if (a == "--pvio" && i + 1 < argc) {
      pvio_path = argv[++i];
    } else if (a == "--out" && i + 1 < argc) {
      out_path = argv[++i];
    } else if (a == "--stream") {
      stream_mode = true;
    } else if (a == "--cam-stride" && i + 1 < argc) {
      cam_stride = std::max(1, std::atoi(argv[++i]));
    }
  }

  // Silence verbose stdout logs in stream mode so stdout stays strictly clean "POSE ..." lines
  ov_core::Printer::setPrintLevel(stream_mode ? "WARNING" : "INFO");

  auto parser = std::make_shared<ov_core::YamlParser>(config_path);
  ov_msckf::VioManagerOptions params;
  params.print_and_load(parser);
  if (!parser->successful()) {
    std::fprintf(stderr, "[pinecam_vio] Failed to parse config: %s\n", config_path.c_str());
    return 2;
  }

  auto vio = std::make_shared<ov_msckf::VioManager>(params);

  FILE *in_fp = nullptr;
  if (stream_mode) {
    in_fp = stdin;
  } else {
    in_fp = std::fopen(pvio_path.c_str(), "rb");
    if (!in_fp) {
      std::fprintf(stderr, "[pinecam_vio] Cannot open: %s\n", pvio_path.c_str());
      return 3;
    }
  }

  std::ofstream out_fp;
  if (!out_path.empty()) {
    out_fp.open(out_path);
    out_fp << "# timestamp(s) tx ty tz qx qy qz qw\n";
  }

  int64_t first_ts_ns = -1;
  constexpr double EPOCH_BASE = 1700000000.0;

  std::vector<uint8_t> payload;
  size_t cam_seen = 0;
  size_t cam_fed = 0;
  size_t imu_fed = 0;
  size_t laser_fed = 0;
  size_t pose_cnt = 0;
  double sum_proc_ms = 0.0;
  double max_proc_ms = 0.0;
  double first_img_t = -1.0;
  double last_img_t = -1.0;
  Eigen::Vector3d p_first(0, 0, 0), p_last(0, 0, 0);
  bool has_first_pose = false;
  double total_path_len = 0.0;

  // Buffer camera frames until IMU timestamps cover t_cam + td_margin so live streaming never feeds frames ahead of IMU
  struct PendingCam {
    double t_cam;
    cv::Mat gray;
  };
  std::deque<PendingCam> pending_cams;
  double last_imu_t = -1.0;
  constexpr double IMU_LEAD_MARGIN_S = 0.030;

  auto process_one_cam = [&](const PendingCam &pc) {
    if (first_img_t < 0.0)
      first_img_t = pc.t_cam;
    last_img_t = pc.t_cam;

    ov_core::CameraData cam_msg;
    cam_msg.timestamp = pc.t_cam;
    cam_msg.sensor_ids.push_back(0);
    cam_msg.images.push_back(pc.gray);
    cam_msg.masks.push_back(cv::Mat::zeros(pc.gray.rows, pc.gray.cols, CV_8UC1));

    auto tf0 = std::chrono::steady_clock::now();
    vio->feed_measurement_camera(cam_msg);
    auto tf1 = std::chrono::steady_clock::now();
    double proc_ms = std::chrono::duration<double, std::milli>(tf1 - tf0).count();
    cam_fed++;
    sum_proc_ms += proc_ms;
    if (proc_ms > max_proc_ms)
      max_proc_ms = proc_ms;

    if (vio->initialized()) {
      auto st = vio->get_state();
      Eigen::Vector3d p = st->_imu->pos();
      // OpenVINS _imu->quat() is q_GtoI (JPL); TUM convention is q_ItoG (Hamilton [x,y,z,w]) = R_GtoI^T
      Eigen::Matrix3d R_ItoG = st->_imu->Rot().transpose();
      Eigen::Quaterniond q_ItoG(R_ItoG);
      q_ItoG.normalize();

      if (!has_first_pose) {
        p_first = p;
        p_last = p;
        has_first_pose = true;
      } else {
        total_path_len += (p - p_last).norm();
        p_last = p;
      }
      pose_cnt++;

      if (out_fp.is_open()) {
        char line[256];
        std::snprintf(line, sizeof(line), "%.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f\n",
                      st->_timestamp, p.x(), p.y(), p.z(), q_ItoG.x(), q_ItoG.y(), q_ItoG.z(), q_ItoG.w());
        out_fp << line;
      }
      if (stream_mode) {
        std::printf("POSE %.6f %.4f %.4f %.4f %.5f %.5f %.5f %.5f %zu %.1f\n",
                    st->_timestamp, p.x(), p.y(), p.z(), q_ItoG.x(), q_ItoG.y(), q_ItoG.z(), q_ItoG.w(),
                    st->_features_SLAM.size(), proc_ms);
        std::fflush(stdout);
      }
    }
  };

  auto flush_ready_cams = [&](double margin_s) {
    while (!pending_cams.empty() && last_imu_t >= pending_cams.front().t_cam + margin_s) {
      PendingCam pc = std::move(pending_cams.front());
      pending_cams.pop_front();
      process_one_cam(pc);
    }
  };

  auto wall_t0 = std::chrono::steady_clock::now();

  PktHeader hdr;
  while (read_exact(in_fp, &hdr, sizeof(hdr))) {
    if (std::memcmp(hdr.magic, "PVIO", 4) != 0) {
      std::fprintf(stderr, "[pinecam_vio] Bad PVIO magic, stopping.\n");
      break;
    }
    payload.resize(hdr.plen);
    if (hdr.plen > 0 && !read_exact(in_fp, payload.data(), hdr.plen)) {
      break;
    }

    if (first_ts_ns < 0 && (hdr.ptype == PKT_IMU || hdr.ptype == PKT_IMG || hdr.ptype == PKT_IMG_JPEG || hdr.ptype == PKT_LASER)) {
      first_ts_ns = hdr.ts_ns;
    }

    if (hdr.ptype == PKT_IMU) {
      size_t n_samp = hdr.plen / sizeof(ImuSample);
      for (size_t i = 0; i < n_samp; ++i) {
        ImuSample s;
        std::memcpy(&s, payload.data() + i * sizeof(ImuSample), sizeof(ImuSample));
        ov_core::ImuData imu_msg;
        imu_msg.timestamp = EPOCH_BASE + (s.ts_ns - first_ts_ns) * 1e-9;
        imu_msg.wm << s.gx, s.gy, s.gz;
        imu_msg.am << s.ax, s.ay, s.az;
        vio->feed_measurement_imu(imu_msg);
        if (imu_msg.timestamp > last_imu_t)
          last_imu_t = imu_msg.timestamp;
        imu_fed++;
      }
      flush_ready_cams(IMU_LEAD_MARGIN_S);
    } else if (hdr.ptype == PKT_LASER) {
      size_t n_las = hdr.plen / sizeof(LaserSample);
      for (size_t i = 0; i < n_las; ++i) {
        LaserSample ls;
        std::memcpy(&ls, payload.data() + i * sizeof(LaserSample), sizeof(LaserSample));
        if (ls.dist_mm >= 250 && ls.dist_mm <= 12000) {
          double t_las = EPOCH_BASE + (ls.ts_ns - first_ts_ns) * 1e-9;
          vio->feed_measurement_laser(t_las, ls.dist_mm * 1e-3);
          laser_fed++;
        }
      }
    } else if (hdr.ptype == PKT_IMG || hdr.ptype == PKT_IMG_JPEG) {
      cam_seen++;
      if (((cam_seen - 1) % cam_stride) != 0)
        continue;
      if (hdr.plen <= sizeof(ImgHeader))
        continue;

      ImgHeader ih;
      std::memcpy(&ih, payload.data(), sizeof(ImgHeader));
      cv::Mat gray;
      if (hdr.ptype == PKT_IMG) {
        gray = cv::Mat(ih.height, ih.width, CV_8UC1, payload.data() + sizeof(ImgHeader)).clone();
      } else {
        std::vector<uint8_t> jbuf(payload.begin() + sizeof(ImgHeader), payload.end());
        gray = cv::imdecode(jbuf, cv::IMREAD_GRAYSCALE);
      }
      if (gray.empty())
        continue;

      double t_cam = EPOCH_BASE + (hdr.ts_ns - first_ts_ns) * 1e-9;
      if (stream_mode && pending_cams.size() >= 3) {
        pending_cams.pop_front();
      }
      pending_cams.push_back({t_cam, std::move(gray)});
      flush_ready_cams(IMU_LEAD_MARGIN_S);
    }
  }
  if (!stream_mode) {
    flush_ready_cams(0.0);
  }

  if (!stream_mode && in_fp)
    std::fclose(in_fp);
  if (out_fp.is_open())
    out_fp.close();

  double wall_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - wall_t0).count();
  double data_dur = (first_img_t >= 0.0 && last_img_t > first_img_t) ? (last_img_t - first_img_t) : 0.0;
  double avg_ms = cam_fed > 0 ? (sum_proc_ms / cam_fed) : 0.0;
  double fps_eff = wall_s > 0.0 ? (cam_fed / wall_s) : 0.0;
  double closure_3d = has_first_pose ? (p_last - p_first).norm() : -1.0;
  double dz_mm = has_first_pose ? (p_last.z() - p_first.z()) * 1000.0 : 0.0;
  long hwm_kb = read_vm_hwm_kb();

  std::fprintf(stderr,
               "\n=== PINECAM LOCAL VIO SUMMARY ===\n"
               "  IMU fed       : %zu\n"
               "  Laser fed     : %zu\n"
               "  Cam seen/fed  : %zu / %zu (stride=%d)\n"
               "  Poses out     : %zu\n"
               "  Data duration : %.2f s | Wall time: %.2f s (%.2fx realtime)\n"
               "  Per-frame CPU : avg=%.1f ms | max=%.1f ms | eff_fps=%.1f fps\n"
               "  Path length   : %.2f m | 3D closure: %.3f m (%.2f%%) | dZ: %+.1f mm\n"
               "  Peak RAM(HWM) : %.1f MB\n",
               imu_fed, laser_fed, cam_seen, cam_fed, cam_stride, pose_cnt, data_dur, wall_s,
               (wall_s > 0 ? data_dur / wall_s : 0.0), avg_ms, max_proc_ms, fps_eff,
               total_path_len, closure_3d,
               (total_path_len > 0.1 ? closure_3d * 100.0 / total_path_len : 0.0),
               dz_mm, hwm_kb / 1024.0);
  return 0;
}
