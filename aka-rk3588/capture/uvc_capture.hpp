#ifndef UVC_CAPTURE_HPP
#define UVC_CAPTURE_HPP

#include <cstdint>
#include <cstddef>
#include <pthread.h>

#include <libuvc/libuvc.h>

struct UvcFrameMeta {
    int64_t arrival_us = -1;
    int64_t callback_interval_us = -1;
    uint64_t sequence = 0;
    uint64_t overwritten_total = 0;
    uint64_t dropped_invalid_total = 0;
};

// UVC camera capture wrapper.
// Uses only libuvc functions already used in uvc-fps-c/uvc-fps.c.
// After open(), call getFrame() in a loop; it fills a caller-supplied buffer
// with raw MJPEG bytes.  Call close() when done.
class UvcCapture {
public:
    UvcCapture();
    ~UvcCapture();

    // Open device at zero-based index with requested format.
    // Returns 0 on success, -1 on failure.
    int open(int device_index = 0,
             int width = 640,
             int height = 480,
             int fps = 30);

    void close();

    // 必须在 open() 前启用回调时间戳和覆盖计数。
    // 普通运行默认关闭，避免未开启分段记录时额外读取时钟。
    void enableFrameMetadata(bool enabled) { frame_metadata_enabled_ = enabled; }

    // Apply the requested scheduler priority to libuvc's callback thread on
    // its first frame. Negative values preserve libuvc's default scheduling.
    void setCallbackSchedPriority(int priority) { callback_sched_priority_ = priority; }

    // Drop the image currently cached during chassis/arm motion. An optional
    // count can also discard following complete frames for diagnostics, but
    // live control normally accepts the first new frame after STOP.
    void discardMotionFrames(unsigned int complete_frames = 0);

    // Block until the next frame arrives (or timeout_ms elapses).
    // Copies MJPEG data into buf (capacity cap).
    // Returns number of bytes written, or -1 on error/timeout.
    int getFrame(uint8_t* buf, size_t cap, int timeout_ms = 200,
                 UvcFrameMeta* meta = nullptr);

    int width()  const { return width_;  }
    int height() const { return height_; }

private:
    // Called by libuvc from its internal thread
    static void frame_cb(uvc_frame_t* frame, void* ptr);
    void on_frame(uvc_frame_t* frame);
    void reset_frame_state_locked();

    uvc_context_t*       ctx_  = nullptr;
    uvc_device_handle_t* devh_ = nullptr;
    uvc_stream_ctrl_t    ctrl_ = {};

    int width_  = 640;
    int height_ = 480;

    // Single-slot frame ring: libuvc thread writes, getFrame() reads.
    pthread_mutex_t mutex_;
    pthread_cond_t  cond_;

    uint8_t* pending_data_ = nullptr;
    size_t   pending_len_  = 0;
    size_t   pending_cap_  = 0;
    bool     has_pending_  = false;
    int64_t  pending_arrival_us_ = -1;
    int64_t  pending_callback_interval_us_ = -1;
    int64_t  last_callback_us_ = -1;
    uint64_t pending_sequence_ = 0;
    uint64_t callback_count_ = 0;
    uint64_t overwritten_total_ = 0;
    uint64_t dropped_invalid_total_ = 0;
    unsigned int discard_complete_frames_ = 0;
    bool frame_metadata_enabled_ = false;
    int callback_sched_priority_ = -1;
    bool callback_scheduler_attempted_ = false;
};

#endif // UVC_CAPTURE_HPP
