#include "perf/bench_image.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <string>
#include <vector>

#include "capture/image_decode.hpp"
#include "detect/detect.hpp"
#include "logger.hpp"
#include "perf/timing.hpp"

namespace {

enum class BenchMode {
    InferenceOnly,
    EndToEnd,
};

struct BenchOptions {
    int warmup = 10;
    int repeat = 100;
    BenchMode mode = BenchMode::InferenceOnly;
    std::string csv_path;
    bool infer_log = false;
    detect_output_mode_t output_mode = DETECT_OUTPUT_FP32;
    detect_npu_core_mode_t core_mode = DETECT_NPU_CORES_AUTO;
};

bool parse_nonnegative_int(const char* text, int* value)
{
    if (!text || !*text) return false;
    char* end = nullptr;
    long parsed = strtol(text, &end, 10);
    if (*end != '\0' || parsed < 0 || parsed > 100000000L) return false;
    *value = (int)parsed;
    return true;
}

bool read_file(const char* path, std::vector<uint8_t>& data)
{
    FILE* f = fopen(path, "rb");
    if (!f) return false;
    if (fseek(f, 0, SEEK_END) != 0) {
        fclose(f);
        return false;
    }
    long size = ftell(f);
    if (size <= 0 || fseek(f, 0, SEEK_SET) != 0) {
        fclose(f);
        return false;
    }
    data.resize((size_t)size);
    size_t read_size = fread(data.data(), 1, data.size(), f);
    fclose(f);
    return read_size == data.size();
}

float max_detection_confidence(const std::vector<detection>& dets)
{
    float max_conf = 0.0f;
    for (const detection& det : dets) {
        max_conf = std::max(max_conf, det.score);
    }
    return max_conf;
}

void usage(const char* prog)
{
    LOGI("  %s bench-image <model.rknn> <image.jpg> [options]", prog);
    LOGI("  %s bench-dir   <model.rknn> <image_dir> [options]", prog);
    LOGI("      --warmup N             warm-up iterations (default: 10)");
    LOGI("      --repeat N             measured iterations (default: 100)");
    LOGI("      --mode inference       decode once; benchmark RKNN + postprocess");
    LOGI("      --mode end-to-end      read and decode JPEG on every iteration");
    LOGI("      --csv PATH             write per-iteration CSV");
    LOGI("      --infer-log on|off     print detect logs (default: off)");
    LOGI("      --output-mode fp32|fp16|auto");
    LOGI("      --npu-cores auto|0|1|2|0_1|0_1_2|all");
}

bool has_jpeg_suffix(const std::string& name)
{
    size_t dot = name.find_last_of('.');
    if (dot == std::string::npos) return false;
    std::string suffix = name.substr(dot + 1);
    std::transform(suffix.begin(), suffix.end(), suffix.begin(),
                   [](unsigned char c) { return (char)std::tolower(c); });
    return suffix == "jpg" || suffix == "jpeg";
}

std::vector<std::string> list_jpeg_files(const char* dir_path)
{
    std::vector<std::string> files;
    DIR* dir = opendir(dir_path);
    if (!dir) return files;

    while (dirent* ent = readdir(dir)) {
        if (ent->d_name[0] == '.') continue;
        std::string name = ent->d_name;
        if (!has_jpeg_suffix(name)) continue;
        std::string path = dir_path;
        if (!path.empty() && path[path.size() - 1] != '/') path += "/";
        path += name;
        files.push_back(path);
    }
    closedir(dir);
    std::sort(files.begin(), files.end());
    return files;
}

bool parse_options(int argc, char** argv, BenchOptions* options)
{
    for (int i = 0; i < argc; i++) {
        const char* arg = argv[i];
        if (strcmp(arg, "--warmup") == 0 || strcmp(arg, "--repeat") == 0) {
            if (++i >= argc) {
                LOGE("%s requires an integer value", arg);
                return false;
            }
            int value = 0;
            if (!parse_nonnegative_int(argv[i], &value)) {
                LOGE("Invalid value for %s: %s", arg, argv[i]);
                return false;
            }
            if (strcmp(arg, "--repeat") == 0 && value == 0) {
                LOGE("--repeat must be greater than zero");
                return false;
            }
            if (strcmp(arg, "--warmup") == 0) options->warmup = value;
            else options->repeat = value;
        } else if (strcmp(arg, "--mode") == 0) {
            if (++i >= argc) {
                LOGE("--mode requires inference or end-to-end");
                return false;
            }
            if (strcmp(argv[i], "inference") == 0) {
                options->mode = BenchMode::InferenceOnly;
            } else if (strcmp(argv[i], "end-to-end") == 0) {
                options->mode = BenchMode::EndToEnd;
            } else {
                LOGE("Invalid benchmark mode: %s", argv[i]);
                return false;
            }
        } else if (strcmp(arg, "--csv") == 0) {
            if (++i >= argc || argv[i][0] == '\0') {
                LOGE("--csv requires a file path");
                return false;
            }
            options->csv_path = argv[i];
        } else if (strcmp(arg, "--infer-log") == 0) {
            if (++i >= argc) {
                LOGE("--infer-log requires on or off");
                return false;
            }
            if (strcmp(argv[i], "on") == 0) options->infer_log = true;
            else if (strcmp(argv[i], "off") == 0) options->infer_log = false;
            else {
                LOGE("Invalid --infer-log value: %s", argv[i]);
                return false;
            }
        } else if (strcmp(arg, "--output-mode") == 0) {
            if (++i >= argc) {
                LOGE("--output-mode requires fp32, fp16, or auto");
                return false;
            }
            if (!detect_parse_output_mode(argv[i], &options->output_mode)) {
                LOGE("Invalid --output-mode value: %s", argv[i]);
                return false;
            }
        } else if (strcmp(arg, "--npu-cores") == 0) {
            if (++i >= argc) {
                LOGE("--npu-cores requires auto, 0, 1, 2, 0_1, 0_1_2, or all");
                return false;
            }
            if (!detect_parse_npu_core_mode(argv[i], &options->core_mode)) {
                LOGE("Invalid --npu-cores value: %s", argv[i]);
                return false;
            }
        } else {
            LOGE("Unknown bench-image option: %s", arg);
            return false;
        }
    }
    return true;
}

bool prepare_image(const char* image_path, int model_w, int model_h,
                   MjpegDecoder* decoder,
                   std::vector<uint8_t>* jpeg_buf,
                   std::vector<uint8_t>* rgb_model,
                   int* pad_x, int* pad_y, float* scale,
                   perf::BenchSample* sample)
{
    int64_t t0 = perf::monotonic_us();
    if (!read_file(image_path, *jpeg_buf)) {
        LOGE("Failed to read image file: %s", image_path);
        return false;
    }
    int64_t t1 = perf::monotonic_us();

    if (decoder->decodeLetterbox(jpeg_buf->data(), jpeg_buf->size(),
                                 rgb_model->data(), model_w, model_h,
                                 pad_x, pad_y, scale) != 0) {
        LOGE("Failed to decode JPEG image: %s", image_path);
        return false;
    }
    int64_t t2 = perf::monotonic_us();

    if (sample) {
        sample->file_read_us = t1 - t0;
        sample->decode_preprocess_us = t2 - t1;
    }
    return true;
}

void print_summary(const std::vector<perf::BenchSample>& samples)
{
    int success = 0;
    for (const perf::BenchSample& sample : samples) {
        if (sample.success) success++;
    }
    printf("BENCH_IMAGE_SUMMARY total=%zu success=%d failed=%zu\n",
           samples.size(), success, samples.size() - success);
    perf::print_latency_stats(
        "file_read",
        perf::successful_values(samples, &perf::BenchSample::file_read_us));
    perf::print_latency_stats(
        "decode_preprocess",
        perf::successful_values(samples, &perf::BenchSample::decode_preprocess_us));
    perf::print_latency_stats(
        "rknn_inputs_set",
        perf::successful_detect_values(samples, &perf::DetectStageTiming::inputs_set_us));
    perf::print_latency_stats(
        "rknn_run",
        perf::successful_detect_values(samples, &perf::DetectStageTiming::run_us));
    perf::print_latency_stats(
        "rknn_outputs_get",
        perf::successful_detect_values(samples, &perf::DetectStageTiming::outputs_get_us));
    perf::print_latency_stats(
        "postprocess",
        perf::successful_detect_values(samples, &perf::DetectStageTiming::postprocess_us));
    perf::print_latency_stats(
        "total",
        perf::successful_values(samples, &perf::BenchSample::total_us));
}

bool append_benchmark_csv_with_image(FILE* f, const char* image_path,
                                     const std::vector<perf::BenchSample>& samples)
{
    for (const perf::BenchSample& s : samples) {
        if (fputc('"', f) == EOF) return false;
        for (const char* p = image_path; *p; p++) {
            if (*p == '"' && fputc('"', f) == EOF) return false;
            if (fputc(*p, f) == EOF) return false;
        }
        if (fprintf(f, "\",%d,%d,%lld,%lld,%lld,%lld,%lld,%lld,%lld,%d,%.6f\n",
                    s.iteration, s.success ? 1 : 0,
                    (long long)s.file_read_us,
                    (long long)s.decode_preprocess_us,
                    (long long)s.detect.inputs_set_us,
                    (long long)s.detect.run_us,
                    (long long)s.detect.outputs_get_us,
                    (long long)s.detect.postprocess_us,
                    (long long)s.total_us,
                    s.detection_count,
                    s.max_confidence) < 0) {
            return false;
        }
    }
    return true;
}

bool run_image_benchmark(rknn_app_context_t* rknn_ctx,
                         const char* image_path,
                         const BenchOptions& options,
                         std::vector<perf::BenchSample>* samples)
{
    const int model_w = rknn_ctx->model_width;
    const int model_h = rknn_ctx->model_height;
    std::vector<uint8_t> jpeg_buf;
    std::vector<uint8_t> rgb_model((size_t)model_w * model_h * 3);
    MjpegDecoder decoder;
    int pad_x = 0;
    int pad_y = 0;
    float scale = 1.0f;

    if (!prepare_image(image_path, model_w, model_h, &decoder,
                       &jpeg_buf, &rgb_model,
                       &pad_x, &pad_y, &scale, nullptr)) {
        LOGE("Failed to prepare image: %s", image_path);
        return false;
    }

    const int total_iterations = options.warmup + options.repeat;
    samples->clear();
    samples->reserve(options.repeat);
    std::vector<detection> dets;
    dets.reserve(32);

    for (int i = 0; i < total_iterations; i++) {
        bool measured = i >= options.warmup;
        perf::BenchSample sample;
        sample.iteration = measured ? (i - options.warmup + 1) : 0;

        int64_t total_start = perf::monotonic_us();
        if (options.mode == BenchMode::EndToEnd) {
            if (!prepare_image(image_path, model_w, model_h, &decoder,
                               &jpeg_buf, &rgb_model,
                               &pad_x, &pad_y, &scale, measured ? &sample : nullptr)) {
                LOGE("Iteration %d image preparation failed: %s", i + 1, image_path);
                if (measured) samples->push_back(sample);
                continue;
            }
        }

        dets.clear();
        perf::DetectStageTiming timing;
        int ret = detect_run(rknn_ctx, rgb_model.data(), model_w, model_h,
                             640, 480, pad_x, pad_y, scale,
                             0.50f, 0.45f, dets, &timing, options.infer_log,
                             options.output_mode);
        int64_t total_end = perf::monotonic_us();

        if (measured) {
            sample.detect = timing;
            sample.total_us = total_end - total_start;
            sample.success = ret >= 0;
            sample.detection_count = ret >= 0 ? ret : 0;
            sample.max_confidence = max_detection_confidence(dets);
            samples->push_back(sample);
        }
    }

    return true;
}

} // namespace

int cmd_bench_image(const char* prog, const char* model_path,
                    const char* image_path, int option_argc,
                    char** option_argv)
{
    BenchOptions options;
    if (!parse_options(option_argc, option_argv, &options)) {
        usage(prog);
        return 1;
    }

    rknn_app_context_t rknn_ctx;
    if (detect_init(model_path, &rknn_ctx, options.core_mode) != 0) {
        LOGE("Failed to load model: %s", model_path);
        return 1;
    }

    LOGI("bench-image: mode=%s warmup=%d repeat=%d output=%s npu_cores=%s image=%s",
         options.mode == BenchMode::InferenceOnly ? "inference" : "end-to-end",
         options.warmup, options.repeat,
         detect_output_mode_name(options.output_mode),
         detect_npu_core_mode_name(options.core_mode),
         image_path);

    std::vector<perf::BenchSample> samples;
    if (!run_image_benchmark(&rknn_ctx, image_path, options, &samples)) {
        detect_deinit(&rknn_ctx);
        return 1;
    }

    print_summary(samples);
    if (!options.csv_path.empty()) {
        if (perf::write_benchmark_csv(options.csv_path.c_str(), samples)) {
            LOGI("Wrote benchmark CSV: %s", options.csv_path.c_str());
        } else {
            LOGE("Failed to write benchmark CSV: %s", options.csv_path.c_str());
            detect_deinit(&rknn_ctx);
            return 1;
        }
    }

    detect_deinit(&rknn_ctx);
    return 0;
}

int cmd_bench_dir(const char* prog, const char* model_path,
                  const char* image_dir, int option_argc,
                  char** option_argv)
{
    BenchOptions options;
    options.warmup = 2;
    options.repeat = 10;
    if (!parse_options(option_argc, option_argv, &options)) {
        usage(prog);
        return 1;
    }

    std::vector<std::string> images = list_jpeg_files(image_dir);
    if (images.empty()) {
        LOGE("No .jpg/.jpeg files found in %s", image_dir);
        return 1;
    }

    rknn_app_context_t rknn_ctx;
    if (detect_init(model_path, &rknn_ctx, options.core_mode) != 0) {
        LOGE("Failed to load model: %s", model_path);
        return 1;
    }

    FILE* csv = nullptr;
    if (!options.csv_path.empty()) {
        csv = fopen(options.csv_path.c_str(), "wb");
        if (!csv) {
            LOGE("Failed to open CSV: %s", options.csv_path.c_str());
            detect_deinit(&rknn_ctx);
            return 1;
        }
        fprintf(csv, "image,iteration,success,file_read_us,decode_preprocess_us,"
                     "inputs_set_us,rknn_run_us,outputs_get_us,postprocess_us,"
                     "total_us,detection_count,max_confidence\n");
    }

    LOGI("bench-dir: images=%zu mode=%s warmup=%d repeat=%d output=%s npu_cores=%s dir=%s",
         images.size(),
         options.mode == BenchMode::InferenceOnly ? "inference" : "end-to-end",
         options.warmup, options.repeat,
         detect_output_mode_name(options.output_mode),
         detect_npu_core_mode_name(options.core_mode),
         image_dir);

    std::vector<perf::BenchSample> all_samples;
    std::vector<perf::BenchSample> samples;
    int failed_images = 0;
    for (size_t i = 0; i < images.size(); i++) {
        LOGI("[bench-dir] %zu/%zu %s", i + 1, images.size(), images[i].c_str());
        if (!run_image_benchmark(&rknn_ctx, images[i].c_str(), options, &samples)) {
            failed_images++;
            continue;
        }
        if (csv && !append_benchmark_csv_with_image(csv, images[i].c_str(), samples)) {
            LOGE("Failed to write CSV rows for %s", images[i].c_str());
            fclose(csv);
            detect_deinit(&rknn_ctx);
            return 1;
        }
        all_samples.insert(all_samples.end(), samples.begin(), samples.end());
    }

    if (csv) {
        fclose(csv);
        LOGI("Wrote batch benchmark CSV: %s", options.csv_path.c_str());
    }

    printf("BENCH_DIR_IMAGES total=%zu failed=%d\n", images.size(), failed_images);
    print_summary(all_samples);
    detect_deinit(&rknn_ctx);
    return failed_images == 0 ? 0 : 1;
}
