// Estimates the clock offset between the camera and an external IMU (e.g. a lidar
// scanner's) by cross-correlating gyroscope magnitudes.
//
// The magnitude |omega| is independent of how either sensor is mounted, so no
// extrinsic rotation is needed: both rigidly attached sensors see the same angular
// speed at the same physical instant, and the lag that best lines the two curves up
// is the offset between their clocks.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace insta360 {

// A gyroscope magnitude time series, sorted by time.
struct GyroSeries {
    std::vector<int64_t> t_ns;
    std::vector<double> magnitude_radps;
    std::string source;  // the files the samples came from, for logging
};

// Reads one IMU's logs from `dir` (sorted by name, then merged by timestamp) into one
// series. The first of these that holds samples is used, never two mixed:
//   1. dir/imu*.csv -- a Mandeye session's lidar IMU, or this tool's own imu.csv;
//   2. dir/MURATA_IMU/murata_imu*.csv -- a Mandeye logger's separate Murata IMU (the
//      only gyro in a Hesai-based session, whose imu*.csv files are header-only);
//   3. dir/murata_imu*.csv -- `dir` is that MURATA_IMU folder itself.
// The header picks the columns, so both a Mandeye-style space-separated log
// (`timestamp gyroX gyroY gyroZ ...`, nanoseconds, rad/s) and this tool's own imu.csv
// (`timestamp_ns,...,gyro_x_radps,...`) are accepted. Throws std::runtime_error when
// none of them holds samples.
GyroSeries read_gyro_csv_dir(const std::string& dir);

// A camera timestamp t (ns) lands on the reference clock at
//   t + offset_s + skew * (t - anchor_ns)
// so offset_s is the shift at anchor_ns and skew is the camera clock's rate error.
struct TimeAlignment {
    double offset_s = 0.0;     // add to camera timestamps to land on the reference clock
    double correlation = 0.0;  // Pearson r of the magnitudes at that offset
    double overlap_s = 0.0;    // length of the stretch both series cover at that offset
    bool at_search_edge = false;  // the best lag sits at +/-max_lag_s: likely out of range
    double skew = 0.0;         // reference s per camera s, minus 1 (-6.7e-6: camera 6.7 ppm fast)
    int64_t anchor_ns = 0;     // camera time at which offset_s holds; the skew pivots there
    int skew_windows = 0;      // windows the skew line was fitted to; 0 when none was fitted
    double skew_residual_s = 0.0;  // RMS of the window offsets about the fitted line
    double skew_stderr = 0.0;  // standard error of skew from that scatter (~2e-6 on 80 s)
};

// Finds the offset, within +/-max_lag_s (unbounded when infinite), that maximises the correlation between the
// camera's gyro magnitude (shifted by the offset) and the reference's. A coarse
// 10 ms search is refined on a 1 ms grid and then to sub-millisecond by fitting a
// parabola through the peak. Only lags where the two series overlap for at least
// half of the shorter one are considered. Throws std::runtime_error if the series
// are too short or never overlap enough. The result has no skew; its anchor_ns is
// the middle of the overlap.
TimeAlignment align_gyro_magnitudes(const GyroSeries& reference, const GyroSeries& camera,
                                    double max_lag_s);

// Refines a constant-offset alignment into offset plus clock skew. The overlap is cut
// into windows of window_s; in each, the lag is searched again around `initial`'s,
// within 20 ms plus 100 ppm of the overlap. A line fitted through the per-window
// offsets (one pass of outlier rejection) gives the skew. Windows with little motion
// (r < 0.8) are dropped; when fewer than three remain, `initial` is returned
// unchanged with skew_windows = 0.
TimeAlignment fit_clock_skew(const GyroSeries& reference, const GyroSeries& camera,
                             const TimeAlignment& initial, double window_s = 10.0);

}  // namespace insta360
