// Turns an Insta360 .insv capture into per-camera folders of timestamped JPEG
// frames, plus an optional IMU CSV and per-camera intrinsics sidecar.
#pragma once

#include <cstdint>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace insta360 {

struct Options {
    std::string input_path;
    std::string output_dir;
    int jpeg_quality = 3;
    std::optional<std::string> scale;    // "0.5" or "1440x1440"
    std::optional<int64_t> max_frames;
    int64_t frame_step = 1;    // write only every Nth video frame; 1 keeps all of them
    bool swap_lenses = false;
    bool relative_time = false;
    double time_offset_s = 0.0;  // added to every timestamp written (frames and imu.csv)
    // Folder of an external IMU's imu*.csv logs: when set, the camera clock is shifted
    // onto that IMU's clock by gyro cross-correlation (on top of time_offset_s).
    std::optional<std::string> align_imu_dir;
    double align_max_lag_s = 60.0;  // search window for that shift
    // With align_imu_dir: also fit the camera clock's rate error (ppm drift) instead of
    // a single constant shift.
    bool align_skew = false;
    // How long after the motion the camera stamps its IMU samples; they are moved this
    // much earlier before anything else uses them. 1.5 ms was measured on an X6 against
    // a PPS-locked strobe; 0 leaves the stamps as recorded.
    double imu_lag_s = 0.0015;
    bool include_imu = true;
    bool include_camera_info = true;
    bool force = false;
};

struct Summary {
    std::string output_dir;
    int64_t start_ns = 0;
    int64_t end_ns = 0;
    std::map<std::string, int64_t> counts;  // e.g. "cam_front" -> frames written, "imu" -> samples
    std::vector<std::string> warnings;
    std::optional<double> aligned_offset_s;  // set when align_imu_dir was used
    double aligned_correlation = 0.0;
    std::optional<double> aligned_skew;  // set when align_skew fitted one (-6.7e-6 = 6.7 ppm fast)

    int64_t total() const {
        int64_t sum = 0;
        for (const auto& [_, n] : counts) sum += n;
        return sum;
    }
    double duration_s() const { return end_ns > start_ns ? (end_ns - start_ns) / 1e9 : 0.0; }
};

// Turns a --scale spec into explicit output dimensions. Accepts either a factor
// (0.5) or explicit dimensions (1440x1440). Throws std::invalid_argument on a bad
// spec.
std::pair<int, int> resolve_scale(const std::optional<std::string>& spec, int width, int height);

Summary convert(const Options& options, const std::function<void(const std::string&)>& log = [](const std::string&) {});

}  // namespace insta360
