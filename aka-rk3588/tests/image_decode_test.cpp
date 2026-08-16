#include "capture/image_decode.hpp"

#include <cstdio>
#include <fstream>
#include <iterator>
#include <vector>

int main(int argc, char** argv)
{
    if (argc != 2) {
        std::fprintf(stderr, "usage: %s <640x480.jpg>\n", argv[0]);
        return 2;
    }

    std::ifstream input(argv[1], std::ios::binary);
    std::vector<uint8_t> jpeg{
        std::istreambuf_iterator<char>(input),
        std::istreambuf_iterator<char>()};
    if (jpeg.empty()) return 2;

    MjpegDecoder decoder;
    std::vector<uint8_t> rgb(640 * 640 * 3);
    for (int pass = 0; pass < 2; ++pass) {
        int pad_x = -1;
        int pad_y = -1;
        float scale = 0.0f;
        if (decoder.decodeLetterbox(jpeg.data(), jpeg.size(), rgb.data(),
                                    640, 640,
                                    &pad_x, &pad_y, &scale) != 0) {
            std::fprintf(stderr, "decode pass %d failed\n", pass + 1);
            return 1;
        }
        if (pad_x != 0 || pad_y != 80 || scale < 0.999f || scale > 1.001f) {
            std::fprintf(stderr,
                         "unexpected letterbox pass %d: pad=%d,%d scale=%.3f\n",
                         pass + 1, pad_x, pad_y, scale);
            return 1;
        }
    }

    std::puts("image_decode_test: PASS");
    return 0;
}
