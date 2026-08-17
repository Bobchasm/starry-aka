// UVC capture wrapper for rk3588.
// Logic follows uvc-fps-c/uvc-fps.c - only libuvc functions used there are used here.
#include "uvc_capture.hpp"

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <time.h>

#include "perf/hardware_bench.hpp"

namespace {

int64_t monotonic_us()
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return static_cast<int64_t>(ts.tv_sec) * 1000000LL + ts.tv_nsec / 1000;
}

bool is_complete_mjpeg_frame(const uvc_frame_t* frame)
{
    if (!frame || !frame->data || frame->data_bytes < 4) return false;
    if (frame->frame_format != UVC_FRAME_FORMAT_MJPEG) return false;

    const uint8_t* data = static_cast<const uint8_t*>(frame->data);
    return data[0] == 0xff && data[1] == 0xd8 &&
           data[frame->data_bytes - 2] == 0xff &&
           data[frame->data_bytes - 1] == 0xd9;
}

} // namespace

// ── helpers from uvc-fps.c ────────────────────────────────────────────────────
// UVC_FRAME_FORMAT_MJPEG is defined in libuvc.h - do not redefine

UvcCapture::UvcCapture()
{
    pthread_mutex_init(&mutex_, nullptr);
    pthread_cond_init(&cond_, nullptr);
}

UvcCapture::~UvcCapture()
{
    close();
    free(pending_data_);
    pthread_cond_destroy(&cond_);
    pthread_mutex_destroy(&mutex_);
}

void UvcCapture::reset_frame_state_locked()
{
    pending_len_ = 0;
    has_pending_ = false;
    pending_arrival_us_ = -1;
    pending_callback_interval_us_ = -1;
    last_callback_us_ = -1;
    pending_sequence_ = 0;
    callback_count_ = 0;
    overwritten_total_ = 0;
    dropped_invalid_total_ = 0;
    discard_complete_frames_ = 0;
}

// ── open ──────────────────────────────────────────────────────────────────────
int UvcCapture::open(int device_index, int width, int height, int fps)
{
    close();

    width_  = width;
    height_ = height;
    callback_scheduler_attempted_ = false;

    pthread_mutex_lock(&mutex_);
    reset_frame_state_locked();
    pthread_mutex_unlock(&mutex_);

    // uvc_init
    int res = uvc_init(&ctx_, nullptr);
    if (res < 0) {
        fprintf(stderr, "[UvcCapture] uvc_init failed: %s\n", uvc_strerror((uvc_error_t)res));
        return -1;
    }

    // enumerate devices
    uvc_device_t** dev_list = nullptr;
    res = uvc_get_device_list(ctx_, &dev_list);
    if (res < 0) {
        fprintf(stderr, "[UvcCapture] uvc_get_device_list failed: %s\n", uvc_strerror((uvc_error_t)res));
        uvc_exit(ctx_); ctx_ = nullptr;
        return -1;
    }

    uvc_device_t* dev = nullptr;
    for (int i = 0; dev_list[i] != nullptr; i++) {
        if (i == device_index) {
            dev = dev_list[i];
            uvc_ref_device(dev);
            break;
        }
    }
    uvc_free_device_list(dev_list, 1);

    if (!dev) {
        fprintf(stderr, "[UvcCapture] device index %d not found\n", device_index);
        uvc_exit(ctx_); ctx_ = nullptr;
        return -1;
    }

    res = uvc_open(dev, &devh_);
    uvc_unref_device(dev);
    if (res < 0) {
        fprintf(stderr, "[UvcCapture] uvc_open failed: %s\n", uvc_strerror((uvc_error_t)res));
        uvc_exit(ctx_); ctx_ = nullptr;
        return -1;
    }

    // negotiate stream control (MJPEG)
    res = uvc_get_stream_ctrl_format_size(
        devh_, &ctrl_, UVC_FRAME_FORMAT_MJPEG, width, height, fps);
    if (res < 0) {
        fprintf(stderr, "[UvcCapture] uvc_get_stream_ctrl_format_size failed: %s\n", uvc_strerror((uvc_error_t)res));
        uvc_close(devh_); devh_ = nullptr;
        uvc_exit(ctx_);   ctx_  = nullptr;
        return -1;
    }

    // start streaming
    res = uvc_start_streaming(devh_, &ctrl_, frame_cb, this, 0);
    if (res < 0) {
        fprintf(stderr, "[UvcCapture] uvc_start_streaming failed: %s\n", uvc_strerror((uvc_error_t)res));
        uvc_close(devh_); devh_ = nullptr;
        uvc_exit(ctx_);   ctx_  = nullptr;
        return -1;
    }

    printf("[UvcCapture] streaming %dx%d @ %d fps\n", width, height, fps);
    return 0;
}

void UvcCapture::close()
{
    pthread_mutex_lock(&mutex_);
    reset_frame_state_locked();
    pthread_cond_broadcast(&cond_);
    pthread_mutex_unlock(&mutex_);

    if (devh_) {
        uvc_stop_streaming(devh_);
        uvc_close(devh_);
        devh_ = nullptr;
    }
    if (ctx_) {
        uvc_exit(ctx_);
        ctx_ = nullptr;
    }
    callback_scheduler_attempted_ = false;
}

void UvcCapture::discardMotionFrames(unsigned int complete_frames)
{
    pthread_mutex_lock(&mutex_);
    has_pending_ = false;
    if (complete_frames > discard_complete_frames_) {
        discard_complete_frames_ = complete_frames;
    }
    pthread_mutex_unlock(&mutex_);
}

// ── frame callback (libuvc thread) ───────────────────────────────────────────
void UvcCapture::frame_cb(uvc_frame_t* frame, void* ptr)
{
    static_cast<UvcCapture*>(ptr)->on_frame(frame);
}

void UvcCapture::on_frame(uvc_frame_t* frame)
{
    if (!callback_scheduler_attempted_) {
        callback_scheduler_attempted_ = true;
        if (callback_sched_priority_ >= 0) {
            int observed_policy = 0;
            int observed_priority = 0;
            if (configure_current_scheduler(callback_sched_priority_,
                                            &observed_policy,
                                            &observed_priority)) {
                printf("UVC_CALLBACK_SCHED requested_priority=%d policy=%d "
                       "priority=%d scope=stream-thread verified=1\n",
                       callback_sched_priority_, observed_policy,
                       observed_priority);
            } else {
                fprintf(stderr,
                        "[UvcCapture] failed to configure callback priority %d\n",
                        callback_sched_priority_);
            }
        }
    }

    if (!frame->data || frame->data_bytes == 0) return;

    const int64_t arrival_us = frame_metadata_enabled_ ? monotonic_us() : -1;

    pthread_mutex_lock(&mutex_);

    if (!is_complete_mjpeg_frame(frame)) {
        dropped_invalid_total_++;
        if (dropped_invalid_total_ <= 8) {
            const uint8_t* data = static_cast<const uint8_t*>(frame->data);
            const unsigned h0 = frame->data_bytes > 0 ? data[0] : 0;
            const unsigned h1 = frame->data_bytes > 1 ? data[1] : 0;
            const unsigned t0 = frame->data_bytes > 1 ? data[frame->data_bytes - 2] : 0;
            const unsigned t1 = frame->data_bytes > 0 ? data[frame->data_bytes - 1] : 0;
            fprintf(stderr,
                    "[UvcCapture] drop invalid MJPEG frame: fmt=%d len=%zu head=%02x%02x tail=%02x%02x dropped=%llu\n",
                    frame->frame_format, frame->data_bytes, h0, h1, t0, t1,
                    static_cast<unsigned long long>(dropped_invalid_total_));
        }
        pthread_mutex_unlock(&mutex_);
        return;
    }

    if (discard_complete_frames_ > 0) {
        discard_complete_frames_--;
        pthread_mutex_unlock(&mutex_);
        return;
    }

    // Grow buffer if needed
    if (pending_cap_ < frame->data_bytes) {
        free(pending_data_);
        pending_data_ = static_cast<uint8_t*>(malloc(frame->data_bytes));
        pending_cap_  = pending_data_ ? frame->data_bytes : 0;
    }

    if (pending_data_) {
        if (frame_metadata_enabled_ && has_pending_) overwritten_total_++;
        memcpy(pending_data_, frame->data, frame->data_bytes);
        pending_len_ = frame->data_bytes;
        if (frame_metadata_enabled_) {
            pending_arrival_us_ = arrival_us;
            pending_callback_interval_us_ = last_callback_us_ >= 0
                                                ? arrival_us - last_callback_us_
                                                : -1;
            last_callback_us_ = arrival_us;
            pending_sequence_ = ++callback_count_;
        }
        has_pending_ = true;
        pthread_cond_signal(&cond_);
    }

    pthread_mutex_unlock(&mutex_);
}

// ── getFrame ──────────────────────────────────────────────────────────────────
int UvcCapture::getFrame(uint8_t* buf, size_t cap, int timeout_ms,
                         UvcFrameMeta* meta)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec  += timeout_ms / 1000;
    ts.tv_nsec += (timeout_ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) { ts.tv_sec++; ts.tv_nsec -= 1000000000L; }

    pthread_mutex_lock(&mutex_);
    while (!has_pending_) {
        int rc = pthread_cond_timedwait(&cond_, &mutex_, &ts);
        if (rc != 0) {
            pthread_mutex_unlock(&mutex_);
            return -1; // timeout
        }
    }

    size_t copy_len = pending_len_ < cap ? pending_len_ : cap;
    memcpy(buf, pending_data_, copy_len);
    if (meta) {
        meta->arrival_us = pending_arrival_us_;
        meta->callback_interval_us = pending_callback_interval_us_;
        meta->sequence = pending_sequence_;
        meta->overwritten_total = overwritten_total_;
        meta->dropped_invalid_total = dropped_invalid_total_;
    }
    has_pending_ = false;
    pthread_mutex_unlock(&mutex_);

    return static_cast<int>(copy_len);
}
