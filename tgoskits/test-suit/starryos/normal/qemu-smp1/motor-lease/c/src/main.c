#define _GNU_SOURCE

#include <errno.h>
#include <pthread.h>
#include <sched.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/syscall.h>
#include <time.h>
#include <unistd.h>

struct lease_watchdog {
    pthread_mutex_t mutex;
    pthread_cond_t cond;
    pthread_t thread;
    bool active;
    bool shutdown;
    int64_t deadline_us;
    unsigned int expiry_stops;
    int64_t last_stop_us;
    int worker_error;
};

static int64_t clock_us(clockid_t clock_id)
{
    struct timespec ts;
    if (clock_gettime(clock_id, &ts) != 0) {
        perror("clock_gettime");
        exit(1);
    }
    return (int64_t)ts.tv_sec * 1000000LL + ts.tv_nsec / 1000LL;
}

static void sleep_us(int64_t delay_us)
{
    struct timespec request = {
        .tv_sec = delay_us / 1000000,
        .tv_nsec = (delay_us % 1000000) * 1000,
    };
    while (nanosleep(&request, &request) != 0) {
        if (errno != EINTR) {
            perror("nanosleep");
            exit(1);
        }
    }
}

static int set_current_priority(int priority)
{
    const int policy = priority == 0 ? SCHED_OTHER : SCHED_RR;
    const struct sched_param param = {.sched_priority = priority};
    return (int)syscall(SYS_sched_setscheduler, 0, policy, &param);
}

static void *watchdog_main(void *argument)
{
    struct lease_watchdog *watchdog = argument;
    pthread_mutex_lock(&watchdog->mutex);
    while (!watchdog->shutdown) {
        while (!watchdog->shutdown && !watchdog->active) {
            const int rc = pthread_cond_wait(&watchdog->cond, &watchdog->mutex);
            if (rc != 0) {
                watchdog->worker_error = rc;
                watchdog->shutdown = true;
            }
        }
        if (watchdog->shutdown) {
            break;
        }

        const int64_t remaining_us =
            watchdog->deadline_us - clock_us(CLOCK_MONOTONIC);
        if (remaining_us > 0) {
            struct timespec wake;
            if (clock_gettime(CLOCK_REALTIME, &wake) != 0) {
                watchdog->worker_error = errno;
                watchdog->shutdown = true;
                continue;
            }
            wake.tv_sec += remaining_us / 1000000;
            wake.tv_nsec += (remaining_us % 1000000) * 1000;
            if (wake.tv_nsec >= 1000000000L) {
                wake.tv_sec++;
                wake.tv_nsec -= 1000000000L;
            }
            const int rc =
                pthread_cond_timedwait(&watchdog->cond, &watchdog->mutex, &wake);
            if (rc != 0 && rc != ETIMEDOUT) {
                watchdog->worker_error = rc;
                watchdog->shutdown = true;
            }
            continue;
        }

        watchdog->active = false;

        // Mirror the application's motor watchdog: try to enter its short RR
        // action window, execute the fail-closed STOP callback, then restore
        // SCHED_OTHER. This must also preempt a CPU-busy main thread on SMP=1.
        if (set_current_priority(50) != 0) {
            watchdog->worker_error = errno;
            watchdog->shutdown = true;
            continue;
        }
        watchdog->expiry_stops++;
        watchdog->last_stop_us = clock_us(CLOCK_MONOTONIC);
        if (set_current_priority(0) != 0) {
            watchdog->worker_error = errno;
            watchdog->shutdown = true;
        }
    }
    pthread_mutex_unlock(&watchdog->mutex);
    return NULL;
}

static void watchdog_init(struct lease_watchdog *watchdog)
{
    memset(watchdog, 0, sizeof(*watchdog));
    int rc = pthread_mutex_init(&watchdog->mutex, NULL);
    if (rc == 0) {
        rc = pthread_cond_init(&watchdog->cond, NULL);
    }
    if (rc == 0) {
        rc = pthread_create(&watchdog->thread, NULL, watchdog_main, watchdog);
    }
    if (rc != 0) {
        fprintf(stderr, "watchdog initialization failed: %s\n", strerror(rc));
        exit(1);
    }
}

static int64_t watchdog_renew(struct lease_watchdog *watchdog, int64_t lease_us)
{
    const int64_t renewal_us = clock_us(CLOCK_MONOTONIC);
    pthread_mutex_lock(&watchdog->mutex);
    watchdog->deadline_us = renewal_us + lease_us;
    watchdog->active = true;
    pthread_cond_broadcast(&watchdog->cond);
    pthread_mutex_unlock(&watchdog->mutex);
    return renewal_us;
}

static void watchdog_cancel(struct lease_watchdog *watchdog)
{
    pthread_mutex_lock(&watchdog->mutex);
    watchdog->active = false;
    pthread_cond_broadcast(&watchdog->cond);
    pthread_mutex_unlock(&watchdog->mutex);
}

static unsigned int watchdog_stop_count(struct lease_watchdog *watchdog)
{
    pthread_mutex_lock(&watchdog->mutex);
    const unsigned int count = watchdog->expiry_stops;
    pthread_mutex_unlock(&watchdog->mutex);
    return count;
}

static int64_t watchdog_last_stop_us(struct lease_watchdog *watchdog)
{
    pthread_mutex_lock(&watchdog->mutex);
    const int64_t value = watchdog->last_stop_us;
    pthread_mutex_unlock(&watchdog->mutex);
    return value;
}

static void watchdog_destroy(struct lease_watchdog *watchdog)
{
    pthread_mutex_lock(&watchdog->mutex);
    watchdog->shutdown = true;
    watchdog->active = false;
    pthread_cond_broadcast(&watchdog->cond);
    pthread_mutex_unlock(&watchdog->mutex);
    pthread_join(watchdog->thread, NULL);

    if (watchdog->worker_error != 0) {
        fprintf(stderr, "watchdog worker failed: %s\n",
                strerror(watchdog->worker_error));
        exit(1);
    }
    pthread_cond_destroy(&watchdog->cond);
    pthread_mutex_destroy(&watchdog->mutex);
}

static void require(bool condition, const char *message)
{
    if (condition) {
        return;
    }
    fprintf(stderr, "TEST FAILED: %s\n", message);
    exit(1);
}

static void wait_for_stop_count(struct lease_watchdog *watchdog,
                                unsigned int expected, int64_t timeout_us)
{
    const int64_t deadline = clock_us(CLOCK_MONOTONIC) + timeout_us;
    while (clock_us(CLOCK_MONOTONIC) < deadline) {
        if (watchdog_stop_count(watchdog) >= expected) {
            return;
        }
        sleep_us(10000);
    }
    require(false, "watchdog STOP did not arrive before the test deadline");
}

int main(void)
{
    struct lease_watchdog watchdog;
    watchdog_init(&watchdog);

    // A refresh must move the deadline rather than allowing the first timer
    // to stop a newly renewed motor command.
    watchdog_renew(&watchdog, 200000);
    sleep_us(100000);
    const int64_t refreshed_us = watchdog_renew(&watchdog, 200000);
    sleep_us(120000);
    require(watchdog_stop_count(&watchdog) == 0,
            "lease expired before its refreshed deadline");
    wait_for_stop_count(&watchdog, 1, 500000);
    const int64_t renewed_elapsed_us =
        watchdog_last_stop_us(&watchdog) - refreshed_us;
    require(renewed_elapsed_us >= 180000,
            "renewed lease stopped materially too early");
    require(renewed_elapsed_us <= 700000,
            "renewed lease STOP was excessively late");
    printf("MOTOR_LEASE,renewed_expiry_us,%lld\n",
           (long long)renewed_elapsed_us);

    // Explicit cancellation represents the continuous-to-pulse barrier. A
    // stale timed wait must not fire later and stop an unrelated new action.
    const unsigned int before_cancel = watchdog_stop_count(&watchdog);
    watchdog_renew(&watchdog, 180000);
    sleep_us(50000);
    watchdog_cancel(&watchdog);
    sleep_us(230000);
    require(watchdog_stop_count(&watchdog) == before_cancel,
            "cancelled lease produced a stale expiry STOP");
    puts("MOTOR_LEASE,explicit_cancel,passed");

    // Starry on the board currently uses SMP=1. Keep the main thread runnable
    // and CPU-bound; the RR watchdog must still get scheduled and expire.
    const unsigned int before_busy = watchdog_stop_count(&watchdog);
    watchdog_renew(&watchdog, 100000);
    const int64_t busy_until = clock_us(CLOCK_MONOTONIC) + 300000;
    volatile uint64_t value = 1;
    while (clock_us(CLOCK_MONOTONIC) < busy_until) {
        value = value * 6364136223846793005ULL + 1;
    }
    require(value != 0, "busy-loop guard unexpectedly became zero");
    require(watchdog_stop_count(&watchdog) == before_busy + 1,
            "watchdog did not preempt a CPU-busy controller on SMP=1");
    puts("MOTOR_LEASE,smp1_busy_preemption,passed");

    watchdog_destroy(&watchdog);
    puts("MOTOR_LEASE_QEMU_TESTS_PASSED");
    return 0;
}
