// Host-only regression test for the delivery-bucket detector in tennis.cpp.
// It deliberately includes the application translation unit so the test calls
// the exact HSV/component implementation used on Starry, not a reimplementation.

#define main tennis_application_main
#include "../tennis.cpp"
#undef main

#include <cstdio>
#include <vector>

namespace {

void fill(std::vector<uint8_t>& image, uint8_t r, uint8_t g, uint8_t b)
{
    for (size_t i = 0; i < image.size(); i += 3) {
        image[i] = r;
        image[i + 1] = g;
        image[i + 2] = b;
    }
}

void rectangle(std::vector<uint8_t>& image, int x, int y, int w, int h,
               uint8_t r, uint8_t g, uint8_t b)
{
    for (int py = y; py < y + h; ++py) {
        for (int px = x; px < x + w; ++px) {
            uint8_t* pixel = &image[(py * MODEL_W + px) * 3];
            pixel[0] = r;
            pixel[1] = g;
            pixel[2] = b;
        }
    }
}

bool expect(bool condition, const char* text)
{
    if (condition) return true;
    std::fprintf(stderr, "FAIL: %s\n", text);
    return false;
}

} // namespace

int main()
{
    // A 640x480 UVC frame is letterboxed into 640x640 with 80-pixel top/bottom
    // padding.  Draw test objects in that exact model-input coordinate space.
    std::vector<uint8_t> image(static_cast<size_t>(MODEL_W) * MODEL_H * 3);
    bool ok = true;

    fill(image, 160, 160, 160);
    rectangle(image, 250, 220, 150, 110, 230, 20, 20);
    BucketTarget bucket = detect_delivery_bucket(image.data(), MODEL_W, MODEL_H,
                                                   0, 80, 1.0f);
    ok &= expect(bucket.found, "red bucket should be detected");
    ok &= expect(bucket.color == BUCKET_COLOR_RED, "red bucket should win");
    ok &= expect(abs(bucket.cx() - 325) <= 2, "red bucket center should map to source frame");
    ok &= expect(bucket.size() >= 108 && bucket.size() <= 112,
                 "red bucket dimensions should map to source frame");

    fill(image, 160, 160, 160);
    rectangle(image, 250, 220, 150, 110, 20, 40, 230);
    bucket = detect_delivery_bucket(image.data(), MODEL_W, MODEL_H, 0, 80, 1.0f);
    ok &= expect(!bucket.found, "blue region must not be detected as red bucket");

    fill(image, 20, 20, 20);
    bucket = detect_delivery_bucket(image.data(), MODEL_W, MODEL_H, 0, 80, 1.0f);
    ok &= expect(!bucket.found, "black detection disabled: dark frame must not be a bucket");

    const int old_black = BUCKET_ENABLE_BLACK;
    BUCKET_ENABLE_BLACK = 1;
    bucket = detect_delivery_bucket(image.data(), MODEL_W, MODEL_H, 0, 80, 1.0f);
    ok &= expect(!bucket.found, "giant dark component must not be a black bucket");
    BUCKET_ENABLE_BLACK = old_black;

    if (!ok) return 1;
    std::puts("bucket_detection_test: PASS");
    return 0;
}
