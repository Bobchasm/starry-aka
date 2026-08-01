#ifndef PERF_TIMING_HPP
#define PERF_TIMING_HPP

#include <stdint.h>
#include <stdio.h>
#include <vector>

namespace perf {

int64_t monotonic_us();

struct DetectStageTiming {
    int64_t inputs_set_us = 0;
    int64_t run_us = 0;
    int64_t outputs_get_us = 0;
    int64_t postprocess_us = 0;
};

struct BenchSample {
    int iteration = 0;
    bool success = false;
    int64_t file_read_us = 0;
    int64_t decode_preprocess_us = 0;
    DetectStageTiming detect;
    int64_t total_us = 0;
    int detection_count = 0;
    float max_confidence = 0.0f;
};

int64_t percentile_us(const std::vector<int64_t>& sorted_values, double p);
void print_latency_stats(const char* name, std::vector<int64_t> values);
std::vector<int64_t> successful_values(
    const std::vector<BenchSample>& samples,
    int64_t BenchSample::*field);
std::vector<int64_t> successful_detect_values(
    const std::vector<BenchSample>& samples,
    int64_t DetectStageTiming::*field);
bool write_benchmark_csv(const char* path,
                         const std::vector<BenchSample>& samples);

} // namespace perf

#endif // PERF_TIMING_HPP
