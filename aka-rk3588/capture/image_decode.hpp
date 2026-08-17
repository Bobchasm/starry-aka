#ifndef IMAGE_DECODE_HPP
#define IMAGE_DECODE_HPP

#include <stddef.h>
#include <stdint.h>

// Reusable MJPEG decoder for frame loops. Reusing the TurboJPEG handle and
// fallback scratch buffer avoids allocator/setup work on every camera frame.
class MjpegDecoder {
public:
    MjpegDecoder() = default;
    ~MjpegDecoder();

    MjpegDecoder(const MjpegDecoder&) = delete;
    MjpegDecoder& operator=(const MjpegDecoder&) = delete;

    int decodeLetterbox(const uint8_t* jpeg_data, size_t jpeg_len,
                        uint8_t* rgb_out, int out_w, int out_h,
                        int* pad_x = nullptr, int* pad_y = nullptr,
                        float* scale_out = nullptr);

private:
    void* decoder_ = nullptr;
    uint8_t* scratch_ = nullptr;
    size_t scratch_capacity_ = 0;
};

// One-shot compatibility wrapper. Frame loops should keep an MjpegDecoder and
// call decodeLetterbox() so its decoder state and scratch storage are reused.
int decode_mjpeg_letterbox(const uint8_t* jpeg_data, size_t jpeg_len,
                           uint8_t* rgb_out, int out_w, int out_h,
                           int* pad_x = nullptr, int* pad_y = nullptr,
                           float* scale_out = nullptr);

#endif // IMAGE_DECODE_HPP
