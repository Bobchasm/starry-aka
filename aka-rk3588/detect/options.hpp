#ifndef DETECT_OPTIONS_HPP
#define DETECT_OPTIONS_HPP

#include "rknn_api.h"

// Output conversion policy for the merged [1, 5, N] detector head.
// FP32 preserves the historical path. FP16 keeps RKNN output native and only
// expands values read by postprocess, which is useful for benchmark A/B tests.
enum detect_output_mode_t {
    DETECT_OUTPUT_FP32 = 0,
    DETECT_OUTPUT_FP16,
    DETECT_OUTPUT_AUTO,
};

// RK3588 NPU core selection. AUTO preserves the RKNN Runtime default. Explicit
// modes are intended for controlled benchmark comparisons.
enum detect_npu_core_mode_t {
    DETECT_NPU_CORES_AUTO = 0,
    DETECT_NPU_CORES_0,
    DETECT_NPU_CORES_1,
    DETECT_NPU_CORES_2,
    DETECT_NPU_CORES_0_1,
    DETECT_NPU_CORES_0_1_2,
};

const char* detect_output_mode_name(detect_output_mode_t mode);
const char* detect_npu_core_mode_name(detect_npu_core_mode_t mode);

bool detect_parse_output_mode(const char* text, detect_output_mode_t* mode);
bool detect_parse_npu_core_mode(const char* text, detect_npu_core_mode_t* mode);

// Applies an explicit NPU core mode. AUTO intentionally does nothing so the
// runtime default remains the application's baseline behavior.
int detect_apply_npu_core_mode(rknn_context ctx, detect_npu_core_mode_t mode);

#endif // DETECT_OPTIONS_HPP
