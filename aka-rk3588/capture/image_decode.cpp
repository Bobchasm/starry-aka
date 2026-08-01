#include "capture/image_decode.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>

#include <turbojpeg.h>

int decode_mjpeg_letterbox(const uint8_t* jpeg_data, size_t jpeg_len,
                           uint8_t* rgb_out, int out_w, int out_h,
                           int* pad_x, int* pad_y, float* scale_out)
{
    tjhandle tj = tjInitDecompress();
    if (!tj) return -1;

    int w, h, subsamp, colorspace;
    if (tjDecompressHeader3(tj, jpeg_data, jpeg_len,
                            &w, &h, &subsamp, &colorspace) < 0) {
        tjDestroy(tj);
        return -1;
    }

    uint8_t* tmp = static_cast<uint8_t*>(malloc(w * h * 3));
    if (!tmp) {
        tjDestroy(tj);
        return -1;
    }
    int ret = tjDecompress2(tj, jpeg_data, jpeg_len,
                            tmp, w, 0, h, TJPF_RGB, TJFLAG_FASTDCT);
    tjDestroy(tj);
    if (ret < 0) {
        free(tmp);
        return -1;
    }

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
