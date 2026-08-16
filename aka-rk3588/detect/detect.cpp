#include "detect.hpp"

#include <cstdio>
#include <cstring>
#include <cmath>
#include <algorithm>
#include <cstdint>

#include "rknn_api.h"
#include "detect/fp16.hpp"
#include "image_utils.h"
#include "common.h"
#include "perf/hardware_bench.hpp"

// ── NMS ───────────────────────────────────────────────────────────────────────
static float iou_cx(float ax, float ay, float aw, float ah,
                    float bx, float by, float bw, float bh)
{
    float ax1 = ax - aw * 0.5f, ay1 = ay - ah * 0.5f;
    float ax2 = ax + aw * 0.5f, ay2 = ay + ah * 0.5f;
    float bx1 = bx - bw * 0.5f, by1 = by - bh * 0.5f;
    float bx2 = bx + bw * 0.5f, by2 = by + bh * 0.5f;
    float iw = std::max(0.0f, std::min(ax2, bx2) - std::max(ax1, bx1));
    float ih = std::max(0.0f, std::min(ay2, by2) - std::max(ay1, by1));
    float inter = iw * ih;
    float uni = aw * ah + bw * bh - inter;
    return uni > 0 ? inter / uni : 0.0f;
}

int detect_init(const char* model_path, rknn_app_context_t* ctx,
                detect_npu_core_mode_t core_mode)
{
    if (!model_path || !ctx) {
        fprintf(stderr, "[detect] invalid model init arguments\n");
        return -1;
    }
    memset(ctx, 0, sizeof(*ctx));
    if (init_yolov8_model(model_path, ctx) != 0) {
        fprintf(stderr, "[detect] init_yolov8_model failed\n");
        return -1;
    }

    // AUTO intentionally leaves RKNN Runtime untouched, preserving the current
    // Linux/Starry baseline. Explicit masks are only for benchmark A/B tests.
    if (core_mode != DETECT_NPU_CORES_AUTO) {
        const int ret = detect_apply_npu_core_mode(ctx->rknn_ctx, core_mode);
        if (ret != RKNN_SUCC) {
            fprintf(stderr, "[detect] rknn_set_core_mask(%s) failed: %d\n",
                    detect_npu_core_mode_name(core_mode), ret);
            release_yolov8_model(ctx);
            memset(ctx, 0, sizeof(*ctx));
            return -1;
        }
    }
    fprintf(stderr, "[detect] model loaded  w=%d h=%d ch=%d  n_out=%d\n",
            ctx->model_width, ctx->model_height, ctx->model_channel,
            ctx->io_num.n_output);
    fprintf(stderr, "[detect] NPU cores=%s%s\n",
            detect_npu_core_mode_name(core_mode),
            core_mode == DETECT_NPU_CORES_AUTO ? " (runtime default)" : "");
    for (int i = 0; i < (int)ctx->io_num.n_output; i++) {
        rknn_tensor_attr& a = ctx->output_attrs[i];
        fprintf(stderr, "[detect]   out[%d] dims=[%d,%d,%d,%d] type=%s\n",
                i, a.dims[0], a.dims[1], a.dims[2], a.dims[3],
                get_type_string(a.type));
    }
    return 0;
}

void detect_deinit(rknn_app_context_t* ctx)
{
    release_yolov8_model(ctx);
}

int detect_run_npu_once(rknn_app_context_t* ctx,
                        const uint8_t* input_data, size_t input_size,
                        bool* output_valid)
{
    if (output_valid) *output_valid = false;
    if (!ctx || !input_data || input_size == 0 || ctx->io_num.n_output == 0) {
        return -1;
    }

    rknn_input input;
    memset(&input, 0, sizeof(input));
    input.index = 0;
    input.type = RKNN_TENSOR_UINT8;
    input.fmt = RKNN_TENSOR_NHWC;
    input.size = static_cast<uint32_t>(input_size);
    input.buf = const_cast<uint8_t*>(input_data);

    int ret = rknn_inputs_set(ctx->rknn_ctx, 1, &input);
    if (ret < 0) {
        fprintf(stderr, "[detect] rknn_inputs_set %d\n", ret);
        return ret;
    }

    ret = rknn_run(ctx->rknn_ctx, nullptr);
    if (ret < 0) {
        fprintf(stderr, "[detect] rknn_run %d\n", ret);
        return ret;
    }

    const uint32_t output_count = ctx->io_num.n_output;
    std::vector<rknn_output> outputs(output_count);
    memset(outputs.data(), 0, outputs.size() * sizeof(outputs[0]));
    for (uint32_t i = 0; i < output_count; i++) {
        outputs[i].index = i;
        outputs[i].want_float = 0;
    }

    ret = rknn_outputs_get(ctx->rknn_ctx, output_count, outputs.data(), nullptr);
    if (ret < 0) {
        fprintf(stderr, "[detect] rknn_outputs_get %d\n", ret);
        return ret;
    }

    bool valid = true;
    for (const rknn_output& output : outputs) {
        if (!output.buf || output.size == 0) {
            valid = false;
            break;
        }
    }

    const int release_ret =
        rknn_outputs_release(ctx->rknn_ctx, output_count, outputs.data());
    if (release_ret < 0) {
        fprintf(stderr, "[detect] rknn_outputs_release %d\n", release_ret);
        return release_ret;
    }
    if (output_valid) *output_valid = valid;
    return valid ? 0 : -1;
}

// ── Inference ─────────────────────────────────────────────────────────────────
// rgb_data : RGB888 letterboxed to model_w x model_h by decode_mjpeg_letterbox().
// pad_x/y  : pixel offset added during letterbox.
// lbox_scale: scale factor (original → model).
// Outputs bbox in original camera frame (orig_w × orig_h), cx/cy center format.
int detect_run(rknn_app_context_t* ctx,
               const uint8_t* rgb_data, int model_w, int model_h,
               int orig_w, int orig_h,
               int pad_x, int pad_y, float lbox_scale,
               float conf_thresh, float iou_thresh,
               std::vector<detection>& dets,
               perf::DetectStageTiming* timing,
               bool verbose,
               detect_output_mode_t output_mode,
               int npu_sched_priority,
               int64_t* sched_enter_us,
               int64_t* sched_leave_us)
{
    dets.clear();
    if (timing) memset(timing, 0, sizeof(*timing));
    if (sched_enter_us) *sched_enter_us = -1;
    if (sched_leave_us) *sched_leave_us = -1;
    if (!ctx || !rgb_data || ctx->io_num.n_output == 0) {
        fprintf(stderr, "[detect] invalid inference arguments\n");
        return -1;
    }

    const int n_out = ctx->io_num.n_output;
    const bool fp16_compatible =
        n_out == 1 && ctx->output_attrs[0].type == RKNN_TENSOR_FLOAT16;
    if (output_mode == DETECT_OUTPUT_FP16 && !fp16_compatible) {
        fprintf(stderr,
                "[detect] FP16 native output requires one FLOAT16 output tensor\n");
        return -1;
    }
    const bool use_native_fp16 =
        output_mode == DETECT_OUTPUT_FP16 ||
        (output_mode == DETECT_OUTPUT_AUTO && fp16_compatible);

    // 1. Submit input and run inference. Keep capture and JPEG decode at
    // SCHED_OTHER so the UVC worker can assemble the frame that the main
    // thread is waiting for. Elevate only after a complete RGB input exists.
    if (npu_sched_priority >= 0) {
        const int64_t sched_start = perf::monotonic_us();
        if (!set_current_scheduler_priority(npu_sched_priority)) {
            fprintf(stderr, "[detect] failed to enter NPU priority %d\n",
                    npu_sched_priority);
            return -1;
        }
        if (sched_enter_us) {
            *sched_enter_us = perf::monotonic_us() - sched_start;
        }
    }

    rknn_input inputs[1];
    memset(inputs, 0, sizeof(inputs));
    inputs[0].index  = 0;
    inputs[0].type   = RKNN_TENSOR_UINT8;
    inputs[0].fmt    = RKNN_TENSOR_NHWC;
    inputs[0].size   = model_w * model_h * ctx->model_channel;
    inputs[0].buf    = const_cast<unsigned char*>(rgb_data);

    int64_t stage_start = perf::monotonic_us();
    int ret = rknn_inputs_set(ctx->rknn_ctx, 1, inputs);
    int64_t stage_end = perf::monotonic_us();
    if (timing) timing->inputs_set_us = stage_end - stage_start;
    if (ret < 0) {
        if (npu_sched_priority >= 0 && !set_current_scheduler_priority(0)) {
            fprintf(stderr, "[detect] failed to restore SCHED_OTHER after input error\n");
        }
        fprintf(stderr, "[detect] rknn_inputs_set %d\n", ret);
        return -1;
    }

    // 2. Run and wait for the NPU completion interrupt.
    stage_start = perf::monotonic_us();
    ret = rknn_run(ctx->rknn_ctx, nullptr);
    stage_end = perf::monotonic_us();
    if (timing) timing->run_us = stage_end - stage_start;

    bool scheduler_restored = true;
    if (npu_sched_priority >= 0) {
        const int64_t sched_start = perf::monotonic_us();
        scheduler_restored = set_current_scheduler_priority(0);
        if (sched_leave_us) {
            *sched_leave_us = perf::monotonic_us() - sched_start;
        }
    }
    if (ret < 0) { fprintf(stderr, "[detect] rknn_run %d\n", ret); return -1; }
    if (!scheduler_restored) {
        fprintf(stderr, "[detect] failed to restore SCHED_OTHER after NPU window\n");
        return -1;
    }

    // 3. Get either the legacy FP32-converted tensor or the native FP16 tensor.
    // Native FP16 avoids converting low-confidence boxes that postprocess drops.
    std::vector<rknn_output> outputs(n_out);
    memset(outputs.data(), 0, outputs.size() * sizeof(outputs[0]));
    for (int i = 0; i < n_out; i++) {
        outputs[i].index = i;
        outputs[i].want_float = use_native_fp16 ? 0 : 1;
    }
    stage_start = perf::monotonic_us();
    ret = rknn_outputs_get(ctx->rknn_ctx, n_out, outputs.data(), nullptr);
    stage_end = perf::monotonic_us();
    if (timing) timing->outputs_get_us = stage_end - stage_start;
    if (ret < 0) { fprintf(stderr, "[detect] rknn_outputs_get %d\n", ret); return -1; }
    if (!outputs[0].buf) {
        fprintf(stderr, "[detect] output[0] buffer is null\n");
        rknn_outputs_release(ctx->rknn_ctx, n_out, outputs.data());
        return -1;
    }

    // 4. Parse [1, 5, N] — single merged output, conf already sigmoid
    stage_start = perf::monotonic_us();
    const rknn_tensor_attr& oa = ctx->output_attrs[0];
    int d1 = oa.dims[1], d2 = oa.dims[2];
    bool layout_5N = (d1 < d2);
    int N = layout_5N ? d2 : d1;
    int F = layout_5N ? d1 : d2;
    if (N <= 0 || F < 5) {
        fprintf(stderr, "[detect] unsupported output shape: d1=%d d2=%d\n", d1, d2);
        rknn_outputs_release(ctx->rknn_ctx, n_out, outputs.data());
        return -1;
    }
    const size_t value_size = use_native_fp16 ? sizeof(uint16_t) : sizeof(float);
    const size_t required_size = (size_t)N * (size_t)F * value_size;
    if ((size_t)outputs[0].size < required_size) {
        fprintf(stderr, "[detect] output buffer too small: got=%u required=%zu\n",
                outputs[0].size, required_size);
        rknn_outputs_release(ctx->rknn_ctx, n_out, outputs.data());
        return -1;
    }

    float max_conf = 0.0f;

    // 5. Filter + undo letterbox
    std::vector<detection> cands;
    cands.reserve(64);
    auto parse_candidates = [&](auto read_value) {
        for (int j = 0; j < N; j++) {
            const int conf_index = layout_5N ? 4 * N + j : j * F + 4;
            const float conf = read_value(conf_index);
            if (verbose && conf > max_conf) max_conf = conf;
            if (!(conf >= conf_thresh)) continue;

            float cx, cy, w, h;
            if (layout_5N) {
                cx = read_value(0 * N + j);
                cy = read_value(1 * N + j);
                w  = read_value(2 * N + j);
                h  = read_value(3 * N + j);
            } else {
                cx = read_value(j * F + 0);
                cy = read_value(j * F + 1);
                w  = read_value(j * F + 2);
                h  = read_value(j * F + 3);
            }

            // Undo letterbox → original camera frame
            float rx = (cx - pad_x) / lbox_scale;
            float ry = (cy - pad_y) / lbox_scale;
            float rw = w / lbox_scale;
            float rh = h / lbox_scale;
            rx = std::max(0.0f, std::min(rx, (float)orig_w));
            ry = std::max(0.0f, std::min(ry, (float)orig_h));

            detection d;
            d.bbox.x = rx; d.bbox.y = ry;
            d.bbox.w = rw; d.bbox.h = rh;
            d.score = conf; d.cls = 0; d.batch_idx = 0;
            cands.push_back(d);
        }
    };

    if (use_native_fp16) {
        const uint16_t* fp16 = static_cast<const uint16_t*>(outputs[0].buf);
        parse_candidates([&](int index) { return detect_fp16_to_fp32(fp16[index]); });
    } else {
        const float* fp32 = static_cast<const float*>(outputs[0].buf);
        parse_candidates([&](int index) { return fp32[index]; });
    }
    if (verbose) {
        fprintf(stderr, "[detect] output=%s layout=%s N=%d max_conf=%.4f thresh=%.2f\n",
                use_native_fp16 ? "fp16-native" : "fp32-converted",
                layout_5N ? "[5,N]":"[N,5]", N, max_conf, conf_thresh);
    }

    // 6. NMS
    std::sort(cands.begin(), cands.end(),
              [](const detection& a, const detection& b){ return a.score > b.score; });
    std::vector<bool> sup(cands.size(), false);
    for (int i = 0; i < (int)cands.size(); i++) {
        if (sup[i]) continue;
        dets.push_back(cands[i]);
        for (int j = i+1; j < (int)cands.size(); j++) {
            if (!sup[j] &&
                iou_cx(cands[i].bbox.x, cands[i].bbox.y, cands[i].bbox.w, cands[i].bbox.h,
                       cands[j].bbox.x, cands[j].bbox.y, cands[j].bbox.w, cands[j].bbox.h)
                > iou_thresh)
                sup[j] = true;
        }
    }

    rknn_outputs_release(ctx->rknn_ctx, n_out, outputs.data());
    stage_end = perf::monotonic_us();
    if (timing) timing->postprocess_us = stage_end - stage_start;
    if (verbose) {
        fprintf(stderr, "[detect] cands=%d nms=%d\n", (int)cands.size(), (int)dets.size());
    }
    return (int)dets.size();
}
