#include "insta360/imu_align.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <random>
#include <string_view>

#include "test_util.hpp"

using namespace insta360;
namespace fs = std::filesystem;

namespace {

// A handheld-looking angular speed: a few smooth rotation bursts of varying size.
double angular_speed(double t) {
    double w = 0.05;
    const double centers[] = {3.0, 7.5, 11.0, 16.0, 21.5, 26.0};
    const double heights[] = {1.5, 0.8, 2.6, 1.1, 3.0, 0.6};
    for (int i = 0; i < 6; ++i) {
        double d = (t - centers[i]) / 0.6;
        w += heights[i] * std::exp(-d * d);
    }
    return w;
}

// Motion that never stops for long: a burst of varying size every ~1.7 s, so every
// window of a long clip has something to time.
double busy_angular_speed(double t) {
    double w = 0.05;
    int first = std::max(0, static_cast<int>(std::floor((t - 3.0) / 1.7)));
    for (int i = first; i <= first + 4; ++i) {
        double centre = 1.7 * i + 0.4 * std::sin(1.3 * i);
        double height = 0.5 + 0.45 * (i % 5) + 0.3 * (i % 3);
        double d = (t - centre) / 0.35;
        w += height * std::exp(-d * d);
    }
    return w;
}

const int64_t kEpochNs = 1'789'125'000'000'000'000;

// Where a clock that reads `clock_ahead_s` ahead of the truth and runs
// `clock_rate_error` fast (2e-5 = 20 ppm) stamps the true instant t.
int64_t stamp_ns(double t, double clock_ahead_s, double clock_rate_error) {
    return kEpochNs + static_cast<int64_t>(std::llround((t * (1.0 + clock_rate_error) + clock_ahead_s) * 1e9));
}

// Samples `speed` on the true timeline, stamped by such a clock, with a little sensor noise.
GyroSeries sample(double start_s, double end_s, double rate_hz, double clock_ahead_s,
                  unsigned seed, double clock_rate_error = 0.0,
                  double (*speed)(double) = angular_speed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> noise(0.0, 0.01);
    GyroSeries series;
    for (double t = start_s; t < end_s; t += 1.0 / rate_hz) {
        series.t_ns.push_back(stamp_ns(t, clock_ahead_s, clock_rate_error));
        series.magnitude_radps.push_back(speed(t) + noise(rng));
    }
    return series;
}

// How far, in seconds, `alignment` puts the camera's stamp of true instant t from t.
double mapping_error_s(const TimeAlignment& alignment, double t, double clock_ahead_s,
                       double clock_rate_error) {
    int64_t camera_ns = stamp_ns(t, clock_ahead_s, clock_rate_error);
    double mapped_ns = static_cast<double>(camera_ns - kEpochNs) + alignment.offset_s * 1e9 +
                       alignment.skew * static_cast<double>(camera_ns - alignment.anchor_ns);
    return (mapped_ns - t * 1e9) / 1e9;
}

}  // namespace

TEST(align_gyro_magnitudes_recovers_a_known_clock_offset) {
    // Reference at 200 Hz on the true clock; camera at 1 kHz, clock 0.5237 s ahead
    // and covering a longer stretch, like the Insta360 against a lidar logger.
    GyroSeries reference = sample(1.0, 28.0, 200.0, 0.0, 1);
    GyroSeries camera = sample(0.0, 30.0, 1000.0, 0.5237, 2);
    TimeAlignment result = align_gyro_magnitudes(reference, camera, 10.0);
    CHECK_NEAR(result.offset_s, -0.5237, 0.001);
    CHECK(result.correlation > 0.99);
    CHECK(!result.at_search_edge);
}

TEST(align_gyro_magnitudes_handles_a_camera_clock_behind) {
    GyroSeries reference = sample(1.0, 28.0, 200.0, 0.0, 3);
    GyroSeries camera = sample(0.0, 30.0, 1000.0, -2.25, 4);
    CHECK_NEAR(align_gyro_magnitudes(reference, camera, 10.0).offset_s, 2.25, 0.001);
}

TEST(align_gyro_magnitudes_rejects_series_that_never_overlap) {
    GyroSeries reference = sample(0.0, 10.0, 200.0, 0.0, 5);
    GyroSeries camera = sample(0.0, 10.0, 1000.0, 100.0, 6);
    CHECK_THROWS(align_gyro_magnitudes(reference, camera, 5.0));
}

TEST(align_gyro_magnitudes_with_infinite_lag_finds_a_large_offset) {
    const double inf = std::numeric_limits<double>::infinity();
    GyroSeries reference = sample(1.0, 28.0, 200.0, 0.0, 7);
    GyroSeries camera = sample(0.0, 30.0, 1000.0, 3600.0, 8);
    CHECK_THROWS(align_gyro_magnitudes(reference, camera, 60.0));
    TimeAlignment result = align_gyro_magnitudes(reference, camera, inf);
    CHECK_NEAR(result.offset_s, -3600.0, 0.001);
    CHECK(!result.at_search_edge);
}

TEST(fit_clock_skew_recovers_a_known_drift) {
    // Camera 0.5 s ahead and 20 ppm fast over two minutes: 2.4 ms of drift, which a
    // single offset can only split down the middle.
    const double ahead = 0.5, rate_error = 20e-6;
    GyroSeries reference = sample(1.0, 119.0, 400.0, 0.0, 9, 0.0, busy_angular_speed);
    GyroSeries camera = sample(0.0, 120.0, 1000.0, ahead, 10, rate_error, busy_angular_speed);
    TimeAlignment initial = align_gyro_magnitudes(reference, camera, 10.0);
    CHECK(std::abs(mapping_error_s(initial, 110.0, ahead, rate_error)) > 0.5e-3);

    TimeAlignment fitted = fit_clock_skew(reference, camera, initial);
    CHECK(fitted.skew_windows >= 10);
    CHECK_NEAR(fitted.skew, -rate_error, 2e-6);
    CHECK(fitted.skew_residual_s < 0.2e-3);
    CHECK(fitted.skew_stderr > 0.0 && fitted.skew_stderr < 2e-6);
    for (double t : {10.0, 60.0, 110.0}) {
        CHECK_NEAR(mapping_error_s(fitted, t, ahead, rate_error), 0.0, 0.2e-3);
    }
    CHECK_NEAR(fitted.correlation, initial.correlation, 1e-12);
}

TEST(fit_clock_skew_finds_no_drift_when_there_is_none) {
    GyroSeries reference = sample(1.0, 119.0, 400.0, 0.0, 11, 0.0, busy_angular_speed);
    GyroSeries camera = sample(0.0, 120.0, 1000.0, -1.25, 12, 0.0, busy_angular_speed);
    TimeAlignment fitted =
        fit_clock_skew(reference, camera, align_gyro_magnitudes(reference, camera, 10.0));
    CHECK(fitted.skew_windows >= 10);
    CHECK_NEAR(fitted.skew, 0.0, 2e-6);
    CHECK_NEAR(mapping_error_s(fitted, 60.0, -1.25, 0.0), 0.0, 0.2e-3);
}

TEST(fit_clock_skew_falls_back_on_a_short_clip) {
    // 13 s of overlap holds one 10 s window: too few for a line.
    GyroSeries reference = sample(1.0, 14.0, 200.0, 0.0, 13);
    GyroSeries camera = sample(0.0, 15.0, 1000.0, 0.3, 14, 20e-6);
    TimeAlignment initial = align_gyro_magnitudes(reference, camera, 10.0);
    TimeAlignment fitted = fit_clock_skew(reference, camera, initial);
    CHECK_EQ(fitted.skew_windows, 0);
    CHECK(fitted.skew == 0.0);
    CHECK(fitted.offset_s == initial.offset_s);
    CHECK_EQ(fitted.anchor_ns, initial.anchor_ns);
}

TEST(read_gyro_csv_dir_merges_mandeye_and_own_formats) {
    fs::path dir = fs::temp_directory_path() / "insta360_imu_align_test";
    fs::remove_all(dir);
    fs::create_directories(dir);
    {
        std::ofstream a(dir / "imu0001.csv");
        a << "timestamp gyroX gyroY gyroZ accX accY accZ imuId timestampUnix\n"
          << "3000 0 3 4 0 0 1 0 3\n"
          << "4000 1 0 0 0 0 1 0 4\n"
          << "5000 0.5";  // truncated by the logger stopping mid-line
        std::ofstream b(dir / "imu0000.csv");
        b << "timestamp_ns,accel_x_mps2,accel_y_mps2,accel_z_mps2,gyro_x_radps,gyro_y_radps,"
             "gyro_z_radps\n"
          << "1000,0,0,9.8,0,0,2\n"
          << "3000,0,0,9.8,0,3,4\n";  // duplicate of imu0001's first row
        std::ofstream c(dir / "status0000.json");
        c << "{}";
    }
    GyroSeries series = read_gyro_csv_dir(dir.string());
    CHECK_EQ(series.t_ns.size(), 3u);
    CHECK_EQ(series.t_ns[0], 1000);
    CHECK_NEAR(series.magnitude_radps[0], 2.0, 1e-12);
    CHECK_EQ(series.t_ns[1], 3000);
    CHECK_NEAR(series.magnitude_radps[1], 5.0, 1e-12);
    CHECK_EQ(series.t_ns[2], 4000);
    fs::remove_all(dir);
}

namespace {

constexpr std::string_view kMandeyeHeader =
    "timestamp gyroX gyroY gyroZ accX accY accZ imuId timestampUnix\n";
constexpr std::string_view kMurataHeader =
    "timestamp gyroX gyroY gyroZ accX accY accZ timestampUnix\n";

}  // namespace

TEST(read_gyro_csv_dir_falls_back_to_the_murata_imu_of_a_hesai_session) {
    // A Hesai-based Mandeye session: imu*.csv are header-only, the gyro lives in
    // MURATA_IMU/murata_imu_<ns>.csv. Both the session folder and MURATA_IMU itself work.
    fs::path dir = fs::temp_directory_path() / "insta360_imu_align_murata_test";
    fs::remove_all(dir);
    fs::create_directories(dir / "MURATA_IMU");
    {
        std::ofstream(dir / "imu0000.csv") << kMandeyeHeader;
        std::ofstream(dir / "imu0001.csv") << kMandeyeHeader;
        std::ofstream(dir / "MURATA_IMU" / "murata_imu_4000.csv")
            << kMurataHeader << "3000 0 3 4 0 0 1 3000\n"
            << "4000 2 0 0 0 0 1 4000\n";
        std::ofstream(dir / "MURATA_IMU" / "murata_imu_2000.csv")
            << kMurataHeader << "1000 0 0 1 0 0 1 1000\n";
    }
    for (const fs::path& target : {dir, dir / "MURATA_IMU"}) {
        GyroSeries series = read_gyro_csv_dir(target.string());
        CHECK_EQ(series.t_ns.size(), 3u);
        CHECK_EQ(series.t_ns[0], 1000);
        CHECK_NEAR(series.magnitude_radps[1], 5.0, 1e-12);
        CHECK_EQ(series.t_ns[2], 4000);
        CHECK(series.source.find("murata_imu*.csv (2 files)") != std::string::npos);
    }
    fs::remove_all(dir);
}

TEST(read_gyro_csv_dir_prefers_the_lidar_imu_and_never_mixes_sensors) {
    fs::path dir = fs::temp_directory_path() / "insta360_imu_align_both_test";
    fs::remove_all(dir);
    fs::create_directories(dir / "MURATA_IMU");
    {
        std::ofstream(dir / "imu0000.csv") << kMandeyeHeader << "1000 0 0 1 0 0 1 0 1\n"
                                           << "3000 0 0 1 0 0 1 0 3\n";
        std::ofstream(dir / "MURATA_IMU" / "murata_imu_2000.csv")
            << kMurataHeader << "2000 0 0 7 0 0 1 2000\n";
    }
    GyroSeries series = read_gyro_csv_dir(dir.string());
    CHECK_EQ(series.t_ns.size(), 2u);
    CHECK_EQ(series.t_ns[1], 3000);
    fs::remove_all(dir);
}

TEST(read_gyro_csv_dir_rejects_a_folder_without_imu_logs) {
    fs::path dir = fs::temp_directory_path() / "insta360_imu_align_empty_test";
    fs::remove_all(dir);
    fs::create_directories(dir);
    CHECK_THROWS(read_gyro_csv_dir(dir.string()));
    fs::remove_all(dir);
}
