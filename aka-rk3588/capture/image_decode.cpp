#include "capture/image_decode.hpp"

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include <turbojpeg.h>

namespace {

bool find_jpeg_payload(const uint8_t* data, size_t len,
                       const uint8_t** payload, size_t* payload_len)
{
    if (!data || len < 4 || !payload || !payload_len) return false;

    size_t start = 0;
    if (!(data[0] == 0xff && data[1] == 0xd8)) {
        bool found = false;
        for (size_t i = 0; i + 1 < len; i++) {
            if (data[i] == 0xff && data[i + 1] == 0xd8) {
                start = i;
                found = true;
                break;
            }
        }
        if (!found) return false;
    }

    size_t end = len;
    if (!(data[len - 2] == 0xff && data[len - 1] == 0xd9)) {
        bool found = false;
        for (size_t i = len - 2; i > start; i--) {
            if (data[i] == 0xff && data[i + 1] == 0xd9) {
                end = i + 2;
                found = true;
                break;
            }
        }
        if (!found) return false;
    }

    if (end <= start + 2) return false;
    *payload = data + start;
    *payload_len = end - start;
    return true;
}

void log_decode_failure_once(const char* stage, tjhandle tj,
                             const uint8_t* data, size_t len,
                             const uint8_t* payload, size_t payload_len)
{
    static int log_count = 0;
    if (log_count >= 8) return;
    log_count++;

    const char* err = tj ? tjGetErrorStr2(tj) : "turbojpeg init failed";
    unsigned b0 = len > 0 ? data[0] : 0;
    unsigned b1 = len > 1 ? data[1] : 0;
    unsigned e0 = len > 1 ? data[len - 2] : 0;
    unsigned e1 = len > 0 ? data[len - 1] : 0;
    fprintf(stderr,
            "[decode] %s failed: len=%zu payload_len=%zu head=%02x%02x tail=%02x%02x err=%s\n",
            stage, len, payload ? payload_len : 0, b0, b1, e0, e1, err);
}

} // namespace

int decode_mjpeg_letterbox(const uint8_t* jpeg_data, size_t jpeg_len,
                           uint8_t* rgb_out, int out_w, int out_h,
                           int* pad_x, int* pad_y, float* scale_out)
{
    tjhandle tj = tjInitDecompress();
    if (!tj) {
        log_decode_failure_once("init", nullptr, jpeg_data, jpeg_len, nullptr, 0);
        return -1;
    }

    const uint8_t* payload = nullptr;
    size_t payload_len = 0;
    if (!find_jpeg_payload(jpeg_data, jpeg_len, &payload, &payload_len)) {
        log_decode_failure_once("jpeg-boundary", tj, jpeg_data, jpeg_len, nullptr, 0);
        tjDestroy(tj);
        return -1;
    }

    int w, h, subsamp, colorspace;
    if (tjDecompressHeader3(tj, payload, payload_len,
                            &w, &h, &subsamp, &colorspace) < 0) {
        log_decode_failure_once("header", tj, jpeg_data, jpeg_len,
                                payload, payload_len);
        tjDestroy(tj);
        return -1;
    }

    uint8_t* tmp = static_cast<uint8_t*>(malloc(w * h * 3));
    if (!tmp) {
        tjDestroy(tj);
        return -1;
    }
    int ret = tjDecompress2(tj, payload, payload_len,
                            tmp, w, 0, h, TJPF_RGB, TJFLAG_FASTDCT);
    if (ret < 0) {
        log_decode_failure_once("decompress", tj, jpeg_data, jpeg_len,
                                payload, payload_len);
        tjDestroy(tj);
        free(tmp);
        return -1;
    }
    tjDestroy(tj);

    float scale = std::min((float)out_w / w, (float)out_h / h);
    int new_w = (int)(w * scale + 0.5f);
    int new_h = (int)(h * scale + 0.5f);
    int off_x = (out_w - new_w) / 2;
    int off_y = (out_h - new_h) / 2;
    if (pad_x) *pad_x = off_x;
    if (pad_y) *pad_y = off_y;
    if (scale_out) *scale_out = scale;

    memset(rgb_out, 114, out_w * out_h * 3);

    for (int y = 0; y < new_h; y++) {
        int src_y = (int)(y / scale);
        if (src_y >= h) src_y = h - 1;
        for (int x = 0; x < new_w; x++) {
            int src_x = (int)(x / scale);
            if (src_x >= w) src_x = w - 1;
            const uint8_t* src = tmp + (src_y * w + src_x) * 3;
            uint8_t* dst = rgb_out + ((y + off_y) * out_w + (x + off_x)) * 3;
            dst[0] = src[0];
            dst[1] = src[1];
            dst[2] = src[2];
        }
    }

    free(tmp);
    return 0;
}
