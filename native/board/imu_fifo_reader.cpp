// LSM6DSOWTR high-rate hardware FIFO reader over Linux /dev/i2c-1 (0x6B)
// Outputs 36-byte packed binary ImuSample records to stdout (or runs --bench mode).
// Build on MaixCAM2 (PineCam): g++ -O2 -std=c++17 imu_fifo_reader.cpp -o imu_fifo_reader

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <csignal>
#include <ctime>
#include <errno.h>
#include <fcntl.h>
#include <linux/i2c-dev.h>
#include <linux/i2c.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <vector>

namespace {

constexpr const char* DEFAULT_I2C_DEV = "/dev/i2c-1";
constexpr uint8_t LSM6_ADDR = 0x6B;

// LSM6DSOWTR registers
constexpr uint8_t REG_FIFO_CTRL1      = 0x07;
constexpr uint8_t REG_FIFO_CTRL2      = 0x08;
constexpr uint8_t REG_FIFO_CTRL3      = 0x09;
constexpr uint8_t REG_FIFO_CTRL4      = 0x0A;
constexpr uint8_t REG_WHO_AM_I        = 0x0F;
constexpr uint8_t REG_CTRL1_XL        = 0x10;
constexpr uint8_t REG_CTRL2_G         = 0x11;
constexpr uint8_t REG_CTRL3_C         = 0x12;
constexpr uint8_t REG_CTRL10_C        = 0x19;
constexpr uint8_t REG_FIFO_STATUS1    = 0x3A;
constexpr uint8_t REG_FIFO_STATUS2    = 0x3B;
constexpr uint8_t REG_FIFO_DATA_OUT_TAG = 0x78;

constexpr uint8_t WHO_AM_I_EXPECTED   = 0x6C;

// Tag IDs (bits [7:3])
constexpr uint8_t TAG_GYRO_NC         = 0x01;
constexpr uint8_t TAG_ACCEL_NC        = 0x02;
constexpr uint8_t TAG_TIMESTAMP       = 0x04;

// Scales: Accel +/-4g (0.122 mg/LSB), Gyro +/-1000 dps (35.0 mdps/LSB)
constexpr float GRAVITY = 9.80665f;
constexpr float ACC_SCALE = 0.122e-3f * GRAVITY;           // m/s^2 per LSB
constexpr float GYRO_SCALE = 35.0e-3f * (3.14159265358979323846f / 180.0f); // rad/s per LSB
constexpr double HW_TS_STEP_NS = 25000.0;                  // 25 us nominal per LSB

#pragma pack(push, 1)
struct ImuSample {
    int64_t ts_ns;        // Reconstructed CLOCK_MONOTONIC timestamp (ns)
    uint32_t hw_ts_25us;  // Sensor internal 25us hardware timestamp
    float ax, ay, az;     // m/s^2
    float gx, gy, gz;     // rad/s
};
#pragma pack(pop)
static_assert(sizeof(ImuSample) == 36, "ImuSample must be 36 bytes");

volatile sig_atomic_t g_stop = 0;
void handle_signal(int) { g_stop = 1; }

int64_t monotonic_ns() {
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000000LL + ts.tv_nsec;
}

bool i2c_write_reg(int fd, uint8_t reg, uint8_t val) {
    uint8_t buf[2] = {reg, val};
    struct i2c_msg msg{};
    msg.addr = LSM6_ADDR;
    msg.flags = 0;
    msg.len = 2;
    msg.buf = buf;
    struct i2c_rdwr_ioctl_data data{};
    data.msgs = &msg;
    data.nmsgs = 1;
    return ioctl(fd, I2C_RDWR, &data) >= 0;
}

bool i2c_read_regs(int fd, uint8_t start_reg, uint8_t* out, size_t len) {
    struct i2c_msg msgs[2]{};
    msgs[0].addr = LSM6_ADDR;
    msgs[0].flags = 0;
    msgs[0].len = 1;
    msgs[0].buf = &start_reg;

    msgs[1].addr = LSM6_ADDR;
    msgs[1].flags = I2C_M_RD;
    msgs[1].len = static_cast<uint16_t>(len);
    msgs[1].buf = out;

    struct i2c_rdwr_ioctl_data data{};
    data.msgs = msgs;
    data.nmsgs = 2;
    return ioctl(fd, I2C_RDWR, &data) >= 0;
}

int16_t le16(const uint8_t* p) {
    return static_cast<int16_t>(static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8));
}

uint32_t le32(const uint8_t* p) {
    return static_cast<uint32_t>(p[0]) |
           (static_cast<uint32_t>(p[1]) << 8) |
           (static_cast<uint32_t>(p[2]) << 16) |
           (static_cast<uint32_t>(p[3]) << 24);
}

bool init_lsm6dsowtr(int fd, int odr_hz) {
    uint8_t who = 0;
    if (!i2c_read_regs(fd, REG_WHO_AM_I, &who, 1) || who != WHO_AM_I_EXPECTED) {
        fprintf(stderr, "[imu] WHO_AM_I mismatch: got 0x%02x expected 0x%02x\n", who, WHO_AM_I_EXPECTED);
        return false;
    }

    // Software reset
    if (!i2c_write_reg(fd, REG_CTRL3_C, 0x01)) return false;
    usleep(20000);

    // BDU=1 (bit6), IF_INC=1 (bit2)
    if (!i2c_write_reg(fd, REG_CTRL3_C, 0x44)) return false;

    // Put FIFO in bypass mode first to clear stale data
    if (!i2c_write_reg(fd, REG_FIFO_CTRL4, 0x00)) return false;

    uint8_t odr_code = 0x05; // 208 Hz default
    if (odr_hz == 104) odr_code = 0x04;
    else if (odr_hz == 208) odr_code = 0x05;
    else if (odr_hz == 416) odr_code = 0x06;
    else {
        fprintf(stderr, "[imu] Unsupported ODR %d, falling back to 208 Hz\n", odr_hz);
        odr_code = 0x05;
    }

    // CTRL1_XL: ODR | FS_XL=10 (+/-4g) | LPF2_XL_EN=0 -> (odr << 4) | 0x08
    if (!i2c_write_reg(fd, REG_CTRL1_XL, static_cast<uint8_t>((odr_code << 4) | 0x08))) return false;
    // CTRL2_G:  ODR | FS_G=10 (+/-1000 dps) -> (odr << 4) | 0x08
    if (!i2c_write_reg(fd, REG_CTRL2_G, static_cast<uint8_t>((odr_code << 4) | 0x08))) return false;

    // Enable hardware 25us timestamp counter: CTRL10_C bit5 (TIMESTAMP_EN)
    if (!i2c_write_reg(fd, REG_CTRL10_C, 0x20)) return false;

    // FIFO_CTRL1/2: no watermark limit
    if (!i2c_write_reg(fd, REG_FIFO_CTRL1, 0x00)) return false;
    if (!i2c_write_reg(fd, REG_FIFO_CTRL2, 0x00)) return false;

    // FIFO_CTRL3: BDR_GY = odr_code (bits 7:4), BDR_XL = odr_code (bits 3:0)
    if (!i2c_write_reg(fd, REG_FIFO_CTRL3, static_cast<uint8_t>((odr_code << 4) | odr_code))) return false;

    // FIFO_CTRL4: DEC_TS_BATCH = 01 (batch every 1 sample, bits 7:6 = 0x40) | FIFO_MODE = 110 (Continuous, 0x06)
    if (!i2c_write_reg(fd, REG_FIFO_CTRL4, 0x46)) return false;

    return true;
}

} // namespace

int main(int argc, char** argv) {
    int odr_hz = 208;
    double bench_sec = 0.0;
    int poll_us = 10000; // 10 ms poll -> ~2 samples (6 FIFO words = 42 bytes) per I2C burst
    const char* dev_path = DEFAULT_I2C_DEV;

    for (int i = 1; i < argc; ++i) {
        if (strcmp(argv[i], "--odr") == 0 && i + 1 < argc) {
            odr_hz = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--bench") == 0 && i + 1 < argc) {
            bench_sec = atof(argv[++i]);
        } else if (strcmp(argv[i], "--poll-us") == 0 && i + 1 < argc) {
            poll_us = atoi(argv[++i]);
        } else if (strcmp(argv[i], "--dev") == 0 && i + 1 < argc) {
            dev_path = argv[++i];
        }
    }

    signal(SIGINT, handle_signal);
    signal(SIGTERM, handle_signal);
    signal(SIGPIPE, handle_signal);

    int fd = open(dev_path, O_RDWR);
    if (fd < 0) {
        fprintf(stderr, "[imu] Failed to open %s: %s\n", dev_path, strerror(errno));
        return 1;
    }

    if (!init_lsm6dsowtr(fd, odr_hz)) {
        close(fd);
        return 2;
    }

    fprintf(stderr, "[imu] LSM6DSOWTR FIFO initialized on %s @ %d Hz (poll=%dus, +/-4g, +/-1000dps)\n",
            dev_path, odr_hz, poll_us);

    // State for assembling synced (acc, gyro, hw_ts) triplets
    bool has_acc = false, has_gyro = false, has_ts = false;
    float cur_ax = 0, cur_ay = 0, cur_az = 0;
    float cur_gx = 0, cur_gy = 0, cur_gz = 0;
    uint32_t cur_hw_ts = 0;

    // Online clock-offset filter: ts_host_ns ≈ hw_ts_ns + offset_ns
    bool clock_init = false;
    double offset_ns = 0.0;
    uint32_t prev_hw_ts = 0;
    int64_t hw_ts_unwrapped_ticks = 0;

    // Benchmark stats
    int64_t t_start = monotonic_ns();
    int64_t sample_count = 0;
    int64_t burst_count = 0;
    int64_t overflow_count = 0;
    double sum_dt_ms = 0.0, sum_dt2_ms = 0.0, min_dt_ms = 1e9, max_dt_ms = 0.0;
    double sum_burst_us = 0.0, max_burst_us = 0.0;
    int64_t last_sample_ts = 0;

    std::vector<uint8_t> raw_buf(7 * 128);
    std::vector<ImuSample> out_batch;
    out_batch.reserve(64);

    while (!g_stop) {
        if (bench_sec > 0.0 && (monotonic_ns() - t_start) >= static_cast<int64_t>(bench_sec * 1e9)) {
            break;
        }

        uint8_t st[2] = {0, 0};
        int64_t t_b0 = monotonic_ns();
        if (!i2c_read_regs(fd, REG_FIFO_STATUS1, st, 2)) {
            fprintf(stderr, "[imu] Failed to read FIFO_STATUS: %s\n", strerror(errno));
            usleep(2000);
            continue;
        }

        uint16_t words = static_cast<uint16_t>(((st[1] & 0x03) << 8) | st[0]);
        if (st[1] & 0x40) { // FIFO_OVR_IA
            overflow_count++;
        }

        if (words == 0) {
            usleep(poll_us);
            continue;
        }

        // Read in chunks of up to 96 words (672 bytes) per I2C transaction
        while (words > 0 && !g_stop) {
            uint16_t chunk = (words > 96) ? 96 : words;
            size_t bytes = static_cast<size_t>(chunk) * 7;
            if (!i2c_read_regs(fd, REG_FIFO_DATA_OUT_TAG, raw_buf.data(), bytes)) {
                fprintf(stderr, "[imu] FIFO burst read failed (%u words): %s\n", chunk, strerror(errno));
                break;
            }
            int64_t t_burst_end = monotonic_ns();
            double burst_us = static_cast<double>(t_burst_end - t_b0) / 1000.0;
            sum_burst_us += burst_us;
            if (burst_us > max_burst_us) max_burst_us = burst_us;
            burst_count++;

            out_batch.clear();
            for (uint16_t w = 0; w < chunk; ++w) {
                const uint8_t* p = raw_buf.data() + w * 7;
                uint8_t tag = (p[0] >> 3) & 0x1F;
                if (tag == TAG_GYRO_NC) {
                    cur_gx = le16(p + 1) * GYRO_SCALE;
                    cur_gy = le16(p + 3) * GYRO_SCALE;
                    cur_gz = le16(p + 5) * GYRO_SCALE;
                    has_gyro = true;
                } else if (tag == TAG_ACCEL_NC) {
                    cur_ax = le16(p + 1) * ACC_SCALE;
                    cur_ay = le16(p + 3) * ACC_SCALE;
                    cur_az = le16(p + 5) * ACC_SCALE;
                    has_acc = true;
                } else if (tag == TAG_TIMESTAMP) {
                    cur_hw_ts = le32(p + 1);
                    has_ts = true;
                }

                if (has_acc && has_gyro && has_ts) {
                    if (!clock_init) {
                        prev_hw_ts = cur_hw_ts;
                        hw_ts_unwrapped_ticks = 0;
                        offset_ns = static_cast<double>(t_burst_end);
                        clock_init = true;
                    } else {
                        uint32_t delta_ticks = cur_hw_ts - prev_hw_ts; // unsigned wrap-safe
                        prev_hw_ts = cur_hw_ts;
                        hw_ts_unwrapped_ticks += static_cast<int64_t>(delta_ticks);
                    }

                    double hw_ns = static_cast<double>(hw_ts_unwrapped_ticks) * HW_TS_STEP_NS;
                    // Anchor host offset using the newest sample in the burst (slow EMA to track crystal drift without poll jitter)
                    if (w + 3 >= chunk) {
                        double inst_offset = static_cast<double>(t_burst_end) - hw_ns;
                        // Keep offset bounded: host read time is always >= actual sample time
                        offset_ns = 0.995 * offset_ns + 0.005 * inst_offset;
                    }

                    ImuSample s{};
                    s.ts_ns = static_cast<int64_t>(llround(hw_ns + offset_ns));
                    s.hw_ts_25us = cur_hw_ts;
                    s.ax = cur_ax; s.ay = cur_ay; s.az = cur_az;
                    s.gx = cur_gx; s.gy = cur_gy; s.gz = cur_gz;
                    out_batch.push_back(s);

                    if (last_sample_ts > 0) {
                        double dt_ms = static_cast<double>(s.ts_ns - last_sample_ts) / 1e6;
                        sum_dt_ms += dt_ms;
                        sum_dt2_ms += dt_ms * dt_ms;
                        if (dt_ms < min_dt_ms) min_dt_ms = dt_ms;
                        if (dt_ms > max_dt_ms) max_dt_ms = dt_ms;
                    }
                    last_sample_ts = s.ts_ns;
                    sample_count++;

                    has_acc = has_gyro = has_ts = false;
                }
            }

            if (bench_sec <= 0.0 && !out_batch.empty()) {
                size_t wrote = fwrite(out_batch.data(), sizeof(ImuSample), out_batch.size(), stdout);
                if (wrote != out_batch.size()) {
                    g_stop = 1;
                    break;
                }
                fflush(stdout);
            }

            words -= chunk;
            t_b0 = monotonic_ns();
        }

        usleep(poll_us);
    }

    // Stop FIFO cleanly
    i2c_write_reg(fd, REG_FIFO_CTRL4, 0x00);
    close(fd);

    double elapsed_s = static_cast<double>(monotonic_ns() - t_start) / 1e9;
    int64_t n_dt = (sample_count > 1) ? (sample_count - 1) : 1;
    double mean_dt = sum_dt_ms / n_dt;
    double var_dt = (sum_dt2_ms / n_dt) - mean_dt * mean_dt;
    double std_dt = (var_dt > 0.0) ? sqrt(var_dt) : 0.0;
    double mean_burst_us = (burst_count > 0) ? (sum_burst_us / burst_count) : 0.0;

    fprintf(stderr,
            "[imu] Done: samples=%lld elapsed=%.3fs effective_odr=%.2fHz "
            "dt_ms(mean=%.4f std=%.4f min=%.4f max=%.4f) "
            "i2c_burst_us(mean=%.1f max=%.1f) overflows=%lld\n",
            static_cast<long long>(sample_count),
            elapsed_s,
            sample_count / (elapsed_s > 0 ? elapsed_s : 1.0),
            mean_dt, std_dt, min_dt_ms, max_dt_ms,
            mean_burst_us, max_burst_us,
            static_cast<long long>(overflow_count));

    return 0;
}
