#include "insta360/imu_align.hpp"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <numeric>
#include <sstream>
#include <stdexcept>
#include <string_view>

namespace fs = std::filesystem;

namespace insta360 {

namespace {

// Splits on commas and/or whitespace, dropping empty fields.
std::vector<std::string> split_fields(const std::string& line) {
    std::vector<std::string> fields;
    std::string current;
    for (char c : line) {
        if (c == ',' || c == ' ' || c == '\t' || c == '\r') {
            if (!current.empty()) fields.push_back(current);
            current.clear();
        } else {
            current += c;
        }
    }
    if (!current.empty()) fields.push_back(current);
    return fields;
}

int find_column(const std::vector<std::string>& header, std::initializer_list<std::string_view> names) {
    for (std::string_view name : names) {
        auto it = std::find(header.begin(), header.end(), name);
        if (it != header.end()) return static_cast<int>(it - header.begin());
    }
    return -1;
}

void append_csv(const fs::path& path, std::vector<std::pair<int64_t, double>>& samples) {
    std::ifstream in(path);
    std::string line;
    if (!std::getline(in, line)) return;
    auto header = split_fields(line);
    int t_col = find_column(header, {"timestamp", "timestamp_ns"});
    int x_col = find_column(header, {"gyroX", "gyro_x_radps"});
    int y_col = find_column(header, {"gyroY", "gyro_y_radps"});
    int z_col = find_column(header, {"gyroZ", "gyro_z_radps"});
    if (t_col < 0 || x_col < 0 || y_col < 0 || z_col < 0) {
        throw std::runtime_error(path.string() +
                                  ": header has no timestamp/gyro x/y/z columns: " + line);
    }
    int needed = std::max({t_col, x_col, y_col, z_col});
    while (std::getline(in, line)) {
        auto fields = split_fields(line);
        if (static_cast<int>(fields.size()) <= needed) continue;
        try {
            int64_t t = std::stoll(fields[t_col]);
            double x = std::stod(fields[x_col]);
            double y = std::stod(fields[y_col]);
            double z = std::stod(fields[z_col]);
            samples.emplace_back(t, std::sqrt(x * x + y * y + z * z));
        } catch (const std::exception&) {
            // A truncated last line (logger stopped mid-write) is expected; skip it.
        }
    }
}

// A series resampled onto the absolute grid t = k * dt_ns; NaN marks grid points
// that fall into a gap of the source data.
struct Grid {
    int64_t k0 = 0;
    std::vector<double> values;
};

Grid resample(const GyroSeries& series, int64_t dt_ns) {
    // Don't interpolate across dropouts: anything longer than this is a hole.
    const int64_t max_gap_ns = 50'000'000;
    const auto& t = series.t_ns;
    const auto& v = series.magnitude_radps;
    Grid grid;
    int64_t k_first = (t.front() + dt_ns - 1) / dt_ns;
    int64_t k_last = t.back() / dt_ns;
    if (k_last < k_first) return grid;
    grid.k0 = k_first;
    grid.values.assign(static_cast<size_t>(k_last - k_first + 1),
                        std::numeric_limits<double>::quiet_NaN());
    size_t j = 0;
    for (int64_t k = k_first; k <= k_last; ++k) {
        int64_t tk = k * dt_ns;
        while (j + 1 < t.size() && t[j + 1] < tk) ++j;
        if (j + 1 >= t.size()) {
            if (t[j] == tk) grid.values[k - k_first] = v[j];
            continue;
        }
        int64_t span = t[j + 1] - t[j];
        if (span <= 0 || span > max_gap_ns) continue;
        double a = static_cast<double>(tk - t[j]) / static_cast<double>(span);
        grid.values[k - k_first] = v[j] + a * (v[j + 1] - v[j]);
    }
    return grid;
}

size_t valid_count(const Grid& grid) {
    return static_cast<size_t>(std::count_if(grid.values.begin(), grid.values.end(),
                                              [](double x) { return std::isfinite(x); }));
}

struct Score {
    double r = -2.0;
    size_t n = 0;
};

constexpr int64_t kAllBefore = std::numeric_limits<int64_t>::min();
constexpr int64_t kAllAfter = std::numeric_limits<int64_t>::max();

// Pearson r between reference(k) and camera(k + lag) over the grid points both cover,
// limited to reference points k_lo <= k < k_hi.
Score correlate(const Grid& ref, const Grid& cam, int64_t lag, int64_t k_lo = kAllBefore,
                int64_t k_hi = kAllAfter) {
    int64_t k_begin = std::max({ref.k0, cam.k0 - lag, k_lo});
    int64_t k_end = std::min({ref.k0 + static_cast<int64_t>(ref.values.size()),
                              cam.k0 + static_cast<int64_t>(cam.values.size()) - lag, k_hi});
    double sa = 0, sb = 0, saa = 0, sbb = 0, sab = 0;
    size_t n = 0;
    for (int64_t k = k_begin; k < k_end; ++k) {
        double a = ref.values[k - ref.k0];
        double b = cam.values[k + lag - cam.k0];
        if (!std::isfinite(a) || !std::isfinite(b)) continue;
        sa += a;
        sb += b;
        saa += a * a;
        sbb += b * b;
        sab += a * b;
        ++n;
    }
    Score score;
    score.n = n;
    if (n < 2) return score;
    double cov = sab - sa * sb / n;
    double va = saa - sa * sa / n;
    double vb = sbb - sb * sb / n;
    if (va <= 0 || vb <= 0) return score;
    score.r = cov / std::sqrt(va * vb);
    return score;
}

struct Peak {
    int64_t lag = 0;
    Score score;
};

Peak search(const Grid& ref, const Grid& cam, int64_t lag_min, int64_t lag_max, size_t min_n,
            int64_t k_lo = kAllBefore, int64_t k_hi = kAllAfter) {
    Peak best;
    for (int64_t lag = lag_min; lag <= lag_max; ++lag) {
        Score s = correlate(ref, cam, lag, k_lo, k_hi);
        if (s.n >= min_n && s.r > best.score.r) {
            best.lag = lag;
            best.score = s;
        }
    }
    return best;
}

// Sub-step lag: the vertex of the parabola through the peak and its two neighbours,
// or the peak itself when they do not bracket a maximum.
double refine_peak(const Grid& ref, const Grid& cam, const Peak& peak, int64_t k_lo = kAllBefore,
                   int64_t k_hi = kAllAfter) {
    double lag = static_cast<double>(peak.lag);
    Score left = correlate(ref, cam, peak.lag - 1, k_lo, k_hi);
    Score right = correlate(ref, cam, peak.lag + 1, k_lo, k_hi);
    double denom = left.r - 2 * peak.score.r + right.r;
    if (left.n > 0 && right.n > 0 && denom < 0) {
        double shift = 0.5 * (left.r - right.r) / denom;
        if (std::abs(shift) <= 1.0) lag += shift;
    }
    return lag;
}

// The <prefix>*.csv files directly in `dir`, sorted by name; none if `dir` is absent.
std::vector<fs::path> csv_files(const fs::path& dir, std::string_view prefix) {
    std::vector<fs::path> files;
    if (!fs::is_directory(dir)) return files;
    for (const auto& entry : fs::directory_iterator(dir)) {
        std::string name = entry.path().filename().string();
        if (entry.is_regular_file() && name.rfind(prefix, 0) == 0 && entry.path().extension() == ".csv") {
            files.push_back(entry.path());
        }
    }
    std::sort(files.begin(), files.end());
    return files;
}

}  // namespace

GyroSeries read_gyro_csv_dir(const std::string& dir) {
    if (!fs::is_directory(dir)) throw std::runtime_error(dir + " is not a directory");
    const fs::path root(dir);

    // The first of these that yields samples is used alone: two sensors merged into one
    // series would interleave their noise and filtering, and may not share a clock.
    struct Source {
        fs::path folder;
        std::string_view prefix;
    };
    const Source sources[] = {
        {root, "imu"},                        // Mandeye's lidar IMU, or this tool's imu.csv
        {root / "MURATA_IMU", "murata_imu"},  // Mandeye's separate Murata IMU
        {root, "murata_imu"},                 // `dir` is that MURATA_IMU folder itself
    };
    std::string searched;
    for (const auto& source : sources) {
        std::string pattern = (source.folder / (std::string(source.prefix) + "*.csv")).string();
        searched += (searched.empty() ? "" : ", ") + pattern;
        std::vector<fs::path> files = csv_files(source.folder, source.prefix);
        // A Hesai-based Mandeye logs header-only imu*.csv files, so an empty source falls
        // through to the next.
        std::vector<std::pair<int64_t, double>> samples;
        for (const auto& file : files) append_csv(file, samples);
        std::sort(samples.begin(), samples.end());
        samples.erase(std::unique(samples.begin(), samples.end(),
                                  [](const auto& a, const auto& b) { return a.first == b.first; }),
                      samples.end());
        if (samples.size() < 2) continue;

        GyroSeries series;
        series.source = pattern + " (" + std::to_string(files.size()) +
                        (files.size() == 1 ? " file)" : " files)");
        for (const auto& [t, m] : samples) {
            series.t_ns.push_back(t);
            series.magnitude_radps.push_back(m);
        }
        return series;
    }
    throw std::runtime_error("no gyro samples in " + searched);
}

TimeAlignment align_gyro_magnitudes(const GyroSeries& reference, const GyroSeries& camera,
                                    double max_lag_s) {
    if (reference.t_ns.size() < 2 || camera.t_ns.size() < 2) {
        throw std::runtime_error("IMU alignment needs at least two samples in each series");
    }

    // Coarse pass over the whole window.
    const int64_t coarse_ns = 10'000'000;
    Grid ref = resample(reference, coarse_ns);
    Grid cam = resample(camera, coarse_ns);
    size_t min_n = std::min(valid_count(ref), valid_count(cam)) / 2;
    if (min_n < 100) throw std::runtime_error("IMU series too short to align (need > 2 s each)");
    // Only lags where the grids can overlap by min_n points are worth scoring; this
    // also bounds the search when max_lag_s is infinite.
    const int64_t ref_end = ref.k0 + static_cast<int64_t>(ref.values.size());
    const int64_t cam_end = cam.k0 + static_cast<int64_t>(cam.values.size());
    const int64_t n_min = static_cast<int64_t>(min_n);
    int64_t lag_min = cam.k0 - ref_end + n_min;
    int64_t lag_max = cam_end - ref.k0 - n_min;
    const bool bounded = std::isfinite(max_lag_s);
    int64_t max_lag = 0;
    if (bounded) {
        double steps = std::ceil(max_lag_s * 1e9 / coarse_ns);
        max_lag = steps >= 4e18 ? std::numeric_limits<int64_t>::max() / 2
                                : static_cast<int64_t>(steps);
        lag_min = std::max(lag_min, -max_lag);
        lag_max = std::min(lag_max, max_lag);
    }
    Peak coarse = lag_min <= lag_max ? search(ref, cam, lag_min, lag_max, min_n) : Peak{};
    if (coarse.score.n == 0) {
        if (!bounded) {
            throw std::runtime_error(
                "camera and reference IMU never overlap by half their length at any offset");
        }
        throw std::runtime_error(
            "camera and reference IMU never overlap by half their length within +/-" +
            std::to_string(max_lag_s) +
            " s; are both on the same wall clock? If the clocks are further apart, raise "
            "--align-max-lag (or pass inf)");
    }

    // Fine pass: 1 ms steps around the coarse peak.
    const int64_t fine_ns = 1'000'000;
    const int64_t ratio = coarse_ns / fine_ns;
    ref = resample(reference, fine_ns);
    cam = resample(camera, fine_ns);
    min_n = std::min(valid_count(ref), valid_count(cam)) / 2;
    Peak fine = search(ref, cam, coarse.lag * ratio - 2 * ratio, coarse.lag * ratio + 2 * ratio, min_n);
    if (fine.score.n == 0) fine = {coarse.lag * ratio, coarse.score};

    // Sub-millisecond: vertex of the parabola through the peak and its neighbours.
    double lag_steps = refine_peak(ref, cam, fine);

    // camera(t + lag) matches reference(t), so the camera clock reads `lag` ahead and
    // its timestamps need `-lag` to land on the reference clock.
    TimeAlignment result;
    result.offset_s = -lag_steps * fine_ns / 1e9;
    result.correlation = fine.score.r;
    result.overlap_s = fine.score.n * fine_ns / 1e9;
    result.at_search_edge = bounded && std::abs(coarse.lag) >= max_lag;
    // The middle of the overlap, on the camera clock.
    const int64_t k_begin = std::max(ref.k0, cam.k0 - fine.lag);
    const int64_t k_end = std::min(ref.k0 + static_cast<int64_t>(ref.values.size()),
                                   cam.k0 + static_cast<int64_t>(cam.values.size()) - fine.lag);
    result.anchor_ns = ((k_begin + k_end) / 2 + fine.lag) * fine_ns;
    return result;
}

TimeAlignment fit_clock_skew(const GyroSeries& reference, const GyroSeries& camera,
                             const TimeAlignment& initial, double window_s) {
    // A window this poorly matched has too little motion to time anything.
    const double min_window_r = 0.8;
    const int64_t step_ns = 1'000'000;

    TimeAlignment result = initial;
    result.skew = 0.0;
    result.skew_windows = 0;
    result.skew_residual_s = 0.0;
    result.skew_stderr = 0.0;
    if (reference.t_ns.size() < 2 || camera.t_ns.size() < 2 || !(window_s > 0)) return result;

    Grid ref = resample(reference, step_ns);
    Grid cam = resample(camera, step_ns);
    if (ref.values.empty() || cam.values.empty()) return result;

    // The stretch, in reference grid points, that both series cover at the initial lag.
    const int64_t lag0 = std::llround(-initial.offset_s * 1e9 / step_ns);
    const int64_t k_begin = std::max(ref.k0, cam.k0 - lag0);
    const int64_t k_end = std::min(ref.k0 + static_cast<int64_t>(ref.values.size()),
                                   cam.k0 + static_cast<int64_t>(cam.values.size()) - lag0);
    const int64_t window = std::max<int64_t>(2, std::llround(window_s * 1e9 / step_ns));
    if (k_end - k_begin < window) return result;
    // Room for 100 ppm of drift across the whole overlap, on top of the initial lag's
    // own uncertainty.
    const int64_t radius = 20 + static_cast<int64_t>(std::ceil(1e-4 * (k_end - k_begin)));

    // Per window: its centre on the camera clock, in seconds after `base_ns`, and the
    // offset that lands it on the reference clock.
    const int64_t base_ns = (k_begin + lag0) * step_ns;
    struct WindowOffset {
        double t_s;
        double offset_s;
    };
    std::vector<WindowOffset> windows;
    for (int64_t lo = k_begin; lo + window / 2 <= k_end; lo += window) {
        const int64_t hi = std::min(lo + window, k_end);
        const size_t min_n = static_cast<size_t>(window / 2);
        Peak peak = search(ref, cam, lag0 - radius, lag0 + radius, min_n, lo, hi);
        if (peak.score.n == 0 || peak.score.r < min_window_r) continue;
        if (std::abs(peak.lag - lag0) >= radius) continue;  // pinned to the edge: not a peak
        double lag = refine_peak(ref, cam, peak, lo, hi);
        double centre = 0.5 * static_cast<double>(lo + hi) - static_cast<double>(k_begin);
        windows.push_back({(centre + lag - static_cast<double>(lag0)) * step_ns / 1e9,
                           -lag * step_ns / 1e9});
    }

    struct Line {
        double mean_t = 0.0;  // the fit's pivot
        double offset = 0.0;  // offset at mean_t
        double slope = 0.0;
        double sxx = 0.0;  // spread of the window times, for the slope's standard error
        bool ok = false;
        double at(double t) const { return offset + slope * (t - mean_t); }
    };
    auto fit = [](const std::vector<WindowOffset>& points) {
        Line line;
        if (points.size() < 3) return line;
        for (const auto& p : points) {
            line.mean_t += p.t_s;
            line.offset += p.offset_s;
        }
        line.mean_t /= static_cast<double>(points.size());
        line.offset /= static_cast<double>(points.size());
        double sxx = 0.0, sxy = 0.0;
        for (const auto& p : points) {
            sxx += (p.t_s - line.mean_t) * (p.t_s - line.mean_t);
            sxy += (p.t_s - line.mean_t) * (p.offset_s - line.offset);
        }
        if (!(sxx > 0)) return line;
        line.slope = sxy / sxx;
        line.sxx = sxx;
        line.ok = true;
        return line;
    };

    Line line = fit(windows);
    if (!line.ok) return result;

    // One pass of outlier rejection: a window spoiled by a clipped gyro spike or a
    // dropout can sit milliseconds off the line.
    std::vector<double> abs_residuals;
    for (const auto& p : windows) abs_residuals.push_back(std::abs(p.offset_s - line.at(p.t_s)));
    std::vector<double> sorted = abs_residuals;
    std::nth_element(sorted.begin(), sorted.begin() + sorted.size() / 2, sorted.end());
    const double threshold = std::max(3.0 * 1.4826 * sorted[sorted.size() / 2], 0.2e-3);
    std::vector<WindowOffset> kept;
    for (size_t i = 0; i < windows.size(); ++i) {
        if (abs_residuals[i] <= threshold) kept.push_back(windows[i]);
    }
    if (kept.size() < windows.size()) {
        Line refit = fit(kept);
        if (refit.ok) {
            line = refit;
            windows = kept;
        }
    }

    double sum_sq = 0.0;
    for (const auto& p : windows) {
        double r = p.offset_s - line.at(p.t_s);
        sum_sq += r * r;
    }
    result.offset_s = line.offset;
    result.skew = line.slope;
    result.anchor_ns = base_ns + std::llround(line.mean_t * 1e9);
    result.skew_windows = static_cast<int>(windows.size());
    result.skew_residual_s = std::sqrt(sum_sq / static_cast<double>(windows.size()));
    result.skew_stderr = std::sqrt(sum_sq / static_cast<double>(windows.size() - 2) / line.sxx);
    return result;
}

}  // namespace insta360
