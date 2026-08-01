#include "detect/options.hpp"

#include <cstring>

const char* detect_output_mode_name(detect_output_mode_t mode)
{
    switch (mode) {
        case DETECT_OUTPUT_FP16: return "fp16";
        case DETECT_OUTPUT_AUTO: return "auto";
        default: return "fp32";
    }
}

const char* detect_npu_core_mode_name(detect_npu_core_mode_t mode)
{
    switch (mode) {
        case DETECT_NPU_CORES_0: return "0";
        case DETECT_NPU_CORES_1: return "1";
        case DETECT_NPU_CORES_2: return "2";
        case DETECT_NPU_CORES_0_1: return "0_1";
        case DETECT_NPU_CORES_0_1_2: return "0_1_2";
        default: return "auto";
    }
}

bool detect_parse_output_mode(const char* text, detect_output_mode_t* mode)
{
    if (!text || !mode) return false;
    if (strcmp(text, "fp32") == 0) {
        *mode = DETECT_OUTPUT_FP32;
        return true;
    }
    if (strcmp(text, "fp16") == 0) {
        *mode = DETECT_OUTPUT_FP16;
        return true;
    }
    if (strcmp(text, "auto") == 0) {
        *mode = DETECT_OUTPUT_AUTO;
        return true;
    }
    return false;
}

bool detect_parse_npu_core_mode(const char* text, detect_npu_core_mode_t* mode)
{
    if (!text || !mode) return false;
    if (strcmp(text, "auto") == 0) {
        *mode = DETECT_NPU_CORES_AUTO;
        return true;
    }
    if (strcmp(text, "0") == 0) {
        *mode = DETECT_NPU_CORES_0;
        return true;
    }
    if (strcmp(text, "1") == 0) {
        *mode = DETECT_NPU_CORES_1;
        return true;
    }
    if (strcmp(text, "2") == 0) {
        *mode = DETECT_NPU_CORES_2;
        return true;
    }
    if (strcmp(text, "0_1") == 0 || strcmp(text, "01") == 0) {
        *mode = DETECT_NPU_CORES_0_1;
        return true;
    }
    if (strcmp(text, "0_1_2") == 0 || strcmp(text, "012") == 0 ||
        strcmp(text, "all") == 0) {
        *mode = DETECT_NPU_CORES_0_1_2;
        return true;
    }
    return false;
}

static rknn_core_mask to_rknn_core_mask(detect_npu_core_mode_t mode)
{
    switch (mode) {
        case DETECT_NPU_CORES_0: return RKNN_NPU_CORE_0;
        case DETECT_NPU_CORES_1: return RKNN_NPU_CORE_1;
        case DETECT_NPU_CORES_2: return RKNN_NPU_CORE_2;
        case DETECT_NPU_CORES_0_1: return RKNN_NPU_CORE_0_1;
        case DETECT_NPU_CORES_0_1_2: return RKNN_NPU_CORE_0_1_2;
        default: return RKNN_NPU_CORE_AUTO;
    }
}

int detect_apply_npu_core_mode(rknn_context ctx, detect_npu_core_mode_t mode)
{
    if (mode == DETECT_NPU_CORES_AUTO) {
        return RKNN_SUCC;
    }
    return rknn_set_core_mask(ctx, to_rknn_core_mask(mode));
}
