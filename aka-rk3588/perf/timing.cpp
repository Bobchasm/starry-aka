#include "perf/timing.hpp"

#include <algorithm>
#include <time.h>

namespace perf {

int64_t monotonic_us()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000LL;
}

int64_t percentile_us(const std::vector<int64_t>& sorted_values, double p)
{
    if (sorted_values.empty()) return 0;
    double pos = p * (sorted_values.size() - 1);
    size_t lo = (size_t)pos;
    size_t hi = std::min(lo + 1, sorted_values.size() - 1);
    double fraction = pos - lo;
    return (int64_t)(sorted_values[lo] +
                     (sorted_values[hi] - sorted_values[lo]) * fraction + 0.5);
}

void print_latency_stats(const char* name, std::vector<int64_t> values)
{
    if (values.empty()) return;
    std::sort(values.begin(), values.end());
    long double sum = 0.0;
    for (int64_t value : values) sum += value;
    double mean = (double)(sum / values.size());
    printf("  %-22s mean=%8.3f ms  p50=%8.3f  p90=%8.3f  "
           "p95=%8.3f  p99=%8.3f  max=%8.3f\n",
           name, mean / 1000.0,
           percentile_us(values, 0.50) / 1000.0,
           percentile_us(values, 0.90) / 1000.0,
           percentile_us(values, 0.95) / 1000.0,
           percentile_us(values, 0.99) / 1000.0,
           values.back() / 1000.0);
}

std::vector<int64_t> successful_values(
    const std::vector<BenchSample>& samples,
    int64_t BenchSample::*field)
{
    std::vector<int64_t> values;
    values.reserve(samples.size());
    for (const BenchSample& sample : samples) {
        if (sample.success) values.push_back(sample.*field);
    }
    return values;
}

std::vector<int64_t> successful_detect_values(
    const std::vector<BenchSample>& samples,
    int64_t DetectStageTiming::*field)
{
    std::vector<int64_t> values;
    values.reserve(samples.size());
    for (const BenchSample& sample : samples) {
        if (sample.success) values.push_back(sample.detect.*field);
    }
    return values;
}

bool write_benchmark_csv(const char* path,
                         const std::vector<BenchSample>& samples)
{
    FILE* f = fopen(path, "wb");
    if (!f) return false;

    fprintf(f, "iteration,success,file_read_us,decode_preprocess_us,"
               "inputs_set_us,rknn_run_us,outputs_get_us,postprocess_us,"
               "total_us,detection_count,max_confidence\n");
    for (const BenchSample& s : samples) {
        fprintf(f, "%d,%d,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%d,%.6f\n",
                s.iteration, s.success ? 1 : 0,
                (long long)s.file_read_us,
                (long long)s.decode_preprocess_us,
                (long long)s.detect.inputs_set_us,
                (long long)s.detect.run_us,
                (long long)s.detect.outputs_get_us,
                (long long)s.detect.postprocess_us,
                (long long)s.total_us,
                s.detection_count,
                s.max_confidence);
    }

    return fclose(f) == 0;
}

} // namespace perf
