#define _GNU_SOURCE

#include <errno.h>
#include <sched.h>
#include <stdatomic.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <time.h>
#include <unistd.h>

#define BACKGROUND_WORKERS 3
#define IO_WAKEUP_ITERATIONS 32
#define ORDERING_WORK 4000000UL
#define CONTROLLER_PRIORITY 90

struct bench_config {
    int critical_priority;
    int perception_priority;
    size_t latency_samples;
    size_t latency_warmup;
};

static struct bench_config config = {
    .critical_priority = 50,
    .perception_priority = 30,
    .latency_samples = 80,
    .latency_warmup = 10,
};

struct shared_state {
    _Atomic int stop;
    _Atomic uint64_t background_iterations[BACKGROUND_WORKERS];
};

static int failures;

static long parse_long(const char *option, const char *value, long minimum,
                       long maximum)
{
    char *end = NULL;
    errno = 0;
    long parsed = strtol(value, &end, 10);
    if (errno != 0 || end == value || *end != '\0' || parsed < minimum ||
        parsed > maximum) {
        fprintf(stderr, "invalid %s value: %s\n", option, value);
        exit(2);
    }
    return parsed;
}

static void parse_args(int argc, char **argv)
{
    for (int i = 1; i < argc; i++) {
        const char *option = argv[i];
        if (++i >= argc) {
            fprintf(stderr, "missing value for %s\n", option);
            exit(2);
        }
        const char *value = argv[i];

        if (strcmp(option, "--critical-priority") == 0) {
            config.critical_priority =
                (int)parse_long(option, value, 1, CONTROLLER_PRIORITY - 1);
        } else if (strcmp(option, "--perception-priority") == 0) {
            config.perception_priority =
                (int)parse_long(option, value, 1, CONTROLLER_PRIORITY - 1);
        } else if (strcmp(option, "--samples") == 0) {
            config.latency_samples =
                (size_t)parse_long(option, value, 1, 100000);
        } else if (strcmp(option, "--warmup") == 0) {
            config.latency_warmup =
                (size_t)parse_long(option, value, 0, 100000);
        } else {
            fprintf(stderr, "unknown option: %s\n", option);
            exit(2);
        }
    }

    if (config.critical_priority <= config.perception_priority) {
        fprintf(stderr,
                "critical priority must be greater than perception priority\n");
        exit(2);
    }
}

static long os_sched_setscheduler(pid_t pid, int policy,
                                  const struct sched_param *param)
{
    return syscall(SYS_sched_setscheduler, pid, policy, param);
}

static long os_sched_getscheduler(pid_t pid)
{
    return syscall(SYS_sched_getscheduler, pid);
}

static long os_sched_getparam(pid_t pid, struct sched_param *param)
{
    return syscall(SYS_sched_getparam, pid, param);
}

static uint64_t monotonic_ns(void)
{
    struct timespec ts;
    if (clock_gettime(CLOCK_MONOTONIC, &ts) != 0) {
        perror("clock_gettime");
        exit(1);
    }
    return (uint64_t)ts.tv_sec * 1000000000ULL + (uint64_t)ts.tv_nsec;
}

static void pin_cpu0(void)
{
    cpu_set_t set;
    CPU_ZERO(&set);
    CPU_SET(0, &set);
    if (sched_setaffinity(0, sizeof(set), &set) != 0) {
        perror("sched_setaffinity");
        exit(1);
    }
}

static void set_policy(int policy, int priority)
{
    struct sched_param param = {.sched_priority = priority};
    if (os_sched_setscheduler(0, policy, &param) != 0) {
        fprintf(stderr, "sched_setscheduler(%d, %d): %s\n", policy,
                priority, strerror(errno));
        exit(1);
    }

    struct sched_param observed = {.sched_priority = -1};
    long observed_policy = os_sched_getscheduler(0);
    if (observed_policy != policy || os_sched_getparam(0, &observed) != 0 ||
        observed.sched_priority != priority) {
        fprintf(stderr,
                "scheduler readback mismatch: requested=(%d,%d) "
                "observed=(%ld,%d)\n",
                policy, priority, observed_policy, observed.sched_priority);
        exit(1);
    }
}

static void write_byte(int fd, char value)
{
    if (write(fd, &value, 1) != 1) {
        perror("write");
        exit(1);
    }
}

static char read_byte(int fd)
{
    char value;
    if (read(fd, &value, 1) != 1) {
        perror("read");
        exit(1);
    }
    return value;
}

static void write_u64(int fd, uint64_t value)
{
    if (write(fd, &value, sizeof(value)) != (ssize_t)sizeof(value)) {
        perror("write_u64");
        exit(1);
    }
}

static uint64_t read_u64(int fd)
{
    uint64_t value;
    if (read(fd, &value, sizeof(value)) != (ssize_t)sizeof(value)) {
        perror("read_u64");
        exit(1);
    }
    return value;
}

static void burn_cpu(void)
{
    volatile uint64_t value = 0x123456789abcdef0ULL;
    for (unsigned long i = 0; i < ORDERING_WORK; i++) {
        value ^= value << 7;
        value ^= value >> 9;
        value += i | 1UL;
    }
    if (value == 0) {
        write(STDOUT_FILENO, "", 0);
    }
}

static char run_ordering_test(const char *label, int use_priority)
{
    int ready[2];
    int start[2];
    int done[2];
    if (pipe(ready) != 0 || pipe(start) != 0 || pipe(done) != 0) {
        perror("pipe");
        exit(1);
    }

    pid_t low = fork();
    if (low == 0) {
        pin_cpu0();
        write_byte(ready[1], 'L');
        read_byte(start[0]);
        burn_cpu();
        write_byte(done[1], 'L');
        _exit(0);
    }
    if (low < 0) {
        perror("fork low");
        exit(1);
    }
    if (read_byte(ready[0]) != 'L') {
        fprintf(stderr, "unexpected low ready marker\n");
        exit(1);
    }

    if (use_priority) {
        set_policy(SCHED_RR, config.critical_priority);
    }
    pid_t high = fork();
    if (high == 0) {
        pin_cpu0();
        write_byte(ready[1], 'H');
        read_byte(start[0]);
        burn_cpu();
        write_byte(done[1], 'H');
        _exit(0);
    }
    if (high < 0) {
        perror("fork high");
        exit(1);
    }
    if (read_byte(ready[0]) != 'H') {
        fprintf(stderr, "unexpected high ready marker\n");
        exit(1);
    }

    pin_cpu0();
    set_policy(SCHED_RR, CONTROLLER_PRIORITY);
    const char release_both[2] = {'S', 'S'};
    if (write(start[1], release_both, sizeof(release_both)) !=
        (ssize_t)sizeof(release_both)) {
        perror("release ordering workers");
        exit(1);
    }

    char first = read_byte(done[0]);
    char second = read_byte(done[0]);
    set_policy(SCHED_OTHER, 0);

    int low_status;
    int high_status;
    waitpid(low, &low_status, 0);
    waitpid(high, &high_status, 0);
    if (!WIFEXITED(low_status) || WEXITSTATUS(low_status) != 0 ||
        !WIFEXITED(high_status) || WEXITSTATUS(high_status) != 0) {
        failures++;
    }

    printf("SCHED_BENCH,%s_ordering_first,%c\n", label, first);
    printf("SCHED_BENCH,%s_ordering_second,%c\n", label, second);
    return first;
}

static char run_self_demotion_test(void)
{
    int ready[2];
    int contender_start[2];
    int demoter_start[2];
    int done[2];
    if (pipe(ready) != 0 || pipe(contender_start) != 0 ||
        pipe(demoter_start) != 0 || pipe(done) != 0) {
        perror("pipe self demotion");
        exit(1);
    }

    pid_t contender = fork();
    if (contender == 0) {
        pin_cpu0();
        set_policy(SCHED_RR, config.perception_priority);
        write_byte(ready[1], 'C');
        read_byte(contender_start[0]);
        write_byte(done[1], 'C');
        _exit(0);
    }
    if (contender < 0) {
        perror("fork contender");
        exit(1);
    }
    if (read_byte(ready[0]) != 'C') {
        fprintf(stderr, "unexpected contender ready marker\n");
        exit(1);
    }

    pid_t demoter = fork();
    if (demoter == 0) {
        pin_cpu0();
        set_policy(SCHED_RR, config.critical_priority);
        write_byte(ready[1], 'D');
        read_byte(demoter_start[0]);
        set_policy(SCHED_OTHER, 0);
        write_byte(done[1], 'D');
        _exit(0);
    }
    if (demoter < 0) {
        perror("fork demoter");
        exit(1);
    }
    if (read_byte(ready[0]) != 'D') {
        fprintf(stderr, "unexpected demoter ready marker\n");
        exit(1);
    }

    pin_cpu0();
    set_policy(SCHED_RR, CONTROLLER_PRIORITY);
    write_byte(contender_start[1], 'S');
    write_byte(demoter_start[1], 'S');

    char first = read_byte(done[0]);
    char second = read_byte(done[0]);
    set_policy(SCHED_OTHER, 0);

    int contender_status;
    int demoter_status;
    waitpid(contender, &contender_status, 0);
    waitpid(demoter, &demoter_status, 0);
    if (!WIFEXITED(contender_status) || WEXITSTATUS(contender_status) != 0 ||
        !WIFEXITED(demoter_status) || WEXITSTATUS(demoter_status) != 0) {
        failures++;
    }

    printf("SCHED_BENCH,self_demotion_first,%c\n", first);
    printf("SCHED_BENCH,self_demotion_second,%c\n", second);
    return first;
}

static int run_io_wakeup_preemption_test(void)
{
    int ready[2];
    int trigger[2];
    int done[2];
    if (pipe(ready) != 0 || pipe(trigger) != 0 || pipe(done) != 0) {
        perror("pipe I/O wakeup");
        exit(1);
    }

    _Atomic int *ran = mmap(NULL, sizeof(*ran), PROT_READ | PROT_WRITE,
                            MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (ran == MAP_FAILED) {
        perror("mmap I/O wakeup state");
        exit(1);
    }
    atomic_init(ran, 0);

    pid_t waiter = fork();
    if (waiter == 0) {
        pin_cpu0();
        set_policy(SCHED_RR, config.critical_priority);
        write_byte(ready[1], 'R');
        for (int i = 0; i < IO_WAKEUP_ITERATIONS; i++) {
            read_byte(trigger[0]);
            atomic_store_explicit(ran, i + 1, memory_order_release);
            write_byte(done[1], 'D');
        }
        _exit(0);
    }
    if (waiter < 0) {
        perror("fork I/O waiter");
        exit(1);
    }

    pin_cpu0();
    set_policy(SCHED_OTHER, 0);
    if (read_byte(ready[0]) != 'R') {
        fprintf(stderr, "unexpected I/O waiter ready marker\n");
        exit(1);
    }

    // The priority-50 child is now blocked in read(). Waking it from this
    // priority-0 writer must preempt before the writer resumes in userspace.
    int preempted = 1;
    for (int i = 0; i < IO_WAKEUP_ITERATIONS; i++) {
        write_byte(trigger[1], 'T');
        if (atomic_load_explicit(ran, memory_order_acquire) != i + 1) {
            preempted = 0;
        }
        if (read_byte(done[0]) != 'D') {
            fprintf(stderr, "unexpected I/O waiter done marker\n");
            exit(1);
        }
    }

    int status;
    waitpid(waiter, &status, 0);
    if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) {
        failures++;
    }
    munmap(ran, sizeof(*ran));

    printf("SCHED_BENCH,priority_io_wakeup_samples,%d\n",
           IO_WAKEUP_ITERATIONS);
    printf("SCHED_BENCH,priority_io_wakeup_preempted,%d\n", preempted);
    return preempted;
}

static int compare_u64(const void *left, const void *right)
{
    uint64_t a = *(const uint64_t *)left;
    uint64_t b = *(const uint64_t *)right;
    return (a > b) - (a < b);
}

static uint64_t percentile(const uint64_t *sorted, size_t count,
                           unsigned int percentile_value)
{
    size_t index = ((count - 1) * percentile_value + 99) / 100;
    return sorted[index];
}

static void background_worker(struct shared_state *shared, int index)
{
    pin_cpu0();
    uint64_t local = 0;
    while (!atomic_load_explicit(&shared->stop, memory_order_acquire)) {
        local++;
        if ((local & 0xfffffU) == 0) {
            atomic_store_explicit(&shared->background_iterations[index], local,
                                  memory_order_relaxed);
        }
    }
    atomic_store_explicit(&shared->background_iterations[index], local,
                          memory_order_release);
    _exit(0);
}

static void latency_worker(int trigger_fd, int result_fd, int use_priority)
{
    pin_cpu0();
    if (use_priority) {
        set_policy(SCHED_RR, config.perception_priority);
    }

    for (;;) {
        uint64_t trigger = read_u64(trigger_fd);
        if (trigger == UINT64_MAX) {
            _exit(0);
        }
        write_u64(result_fd, monotonic_ns() - trigger);
    }
}

static uint64_t run_latency_test(const char *label, int use_priority)
{
    struct shared_state *shared =
        mmap(NULL, sizeof(*shared), PROT_READ | PROT_WRITE,
             MAP_SHARED | MAP_ANONYMOUS, -1, 0);
    if (shared == MAP_FAILED) {
        perror("mmap");
        exit(1);
    }
    memset(shared, 0, sizeof(*shared));

    pid_t backgrounds[BACKGROUND_WORKERS];
    for (int i = 0; i < BACKGROUND_WORKERS; i++) {
        backgrounds[i] = fork();
        if (backgrounds[i] == 0) {
            background_worker(shared, i);
        }
        if (backgrounds[i] < 0) {
            perror("fork background");
            exit(1);
        }
    }

    int triggers[2];
    int results[2];
    if (pipe(triggers) != 0 || pipe(results) != 0) {
        perror("pipe latency");
        exit(1);
    }

    pid_t worker = fork();
    if (worker == 0) {
        latency_worker(triggers[0], results[1], use_priority);
    }
    if (worker < 0) {
        perror("fork latency worker");
        exit(1);
    }

    pin_cpu0();
    set_policy(SCHED_RR, CONTROLLER_PRIORITY);

    uint64_t *samples = calloc(config.latency_samples, sizeof(*samples));
    if (samples == NULL) {
        perror("calloc latency samples");
        exit(1);
    }
    struct timespec interval = {.tv_sec = 0, .tv_nsec = 1000000};
    size_t iterations = config.latency_warmup + config.latency_samples;
    for (size_t i = 0; i < iterations; i++) {
        nanosleep(&interval, NULL);
        uint64_t trigger = monotonic_ns();
        write_u64(triggers[1], trigger);
        uint64_t latency = read_u64(results[0]);
        if (i >= config.latency_warmup) {
            samples[i - config.latency_warmup] = latency;
        }
    }

    write_u64(triggers[1], UINT64_MAX);
    waitpid(worker, NULL, 0);
    set_policy(SCHED_OTHER, 0);

    atomic_store_explicit(&shared->stop, 1, memory_order_release);
    uint64_t background_total = 0;
    for (int i = 0; i < BACKGROUND_WORKERS; i++) {
        waitpid(backgrounds[i], NULL, 0);
        background_total += atomic_load_explicit(
            &shared->background_iterations[i], memory_order_acquire);
    }

    qsort(samples, config.latency_samples, sizeof(samples[0]), compare_u64);
    uint64_t p50 = percentile(samples, config.latency_samples, 50) / 1000;
    uint64_t p95 = percentile(samples, config.latency_samples, 95) / 1000;
    uint64_t p99 = percentile(samples, config.latency_samples, 99) / 1000;
    uint64_t maximum = samples[config.latency_samples - 1] / 1000;

    printf("SCHED_BENCH,%s_latency_p50_us,%llu\n", label,
           (unsigned long long)p50);
    printf("SCHED_BENCH,%s_latency_p95_us,%llu\n", label,
           (unsigned long long)p95);
    printf("SCHED_BENCH,%s_latency_p99_us,%llu\n", label,
           (unsigned long long)p99);
    printf("SCHED_BENCH,%s_latency_max_us,%llu\n", label,
           (unsigned long long)maximum);
    printf("SCHED_BENCH,%s_background_iterations,%llu\n", label,
           (unsigned long long)background_total);

    free(samples);
    munmap(shared, sizeof(*shared));
    return background_total;
}

int main(int argc, char **argv)
{
    parse_args(argc, argv);
    setbuf(stdout, NULL);
    puts("TEST START: scheduler priority behavior");
    printf("SCHED_BENCH,config,critical=%d,perception=%d,background=0,"
           "samples=%zu,warmup=%zu\n",
           config.critical_priority, config.perception_priority,
           config.latency_samples, config.latency_warmup);

    char baseline_first = run_ordering_test("baseline", 0);
    char priority_first = run_ordering_test("priority", 1);
    char self_demotion_first = run_self_demotion_test();
    int io_wakeup_preempted = run_io_wakeup_preemption_test();
    uint64_t baseline_background = run_latency_test("baseline", 0);
    uint64_t priority_background = run_latency_test("priority", 1);

    printf("SCHED_BENCH,baseline_ordering_observed,%d\n",
           baseline_first == 'L');
    printf("SCHED_BENCH,priority_ordering_observed,%d\n",
           priority_first == 'H');
    printf("SCHED_BENCH,self_demotion_preempted,%d\n",
           self_demotion_first == 'C');
    if (baseline_first != 'L') {
        fprintf(stderr,
                "TEST FAILED: baseline did not preserve wake-up order\n");
        failures++;
    }
    if (priority_first != 'H') {
        fprintf(stderr,
                "TEST FAILED: high-priority task did not run first\n");
        failures++;
    }
    if (self_demotion_first != 'C') {
        fprintf(stderr,
                "TEST FAILED: demoted task did not immediately yield to "
                "higher-priority contender\n");
        failures++;
    }
    if (!io_wakeup_preempted) {
        fprintf(stderr,
                "TEST FAILED: higher-priority I/O waiter did not preempt "
                "the notifier\n");
        failures++;
    }
    if (baseline_background == 0 || priority_background == 0) {
        fprintf(stderr, "TEST FAILED: background tasks made no progress\n");
        failures++;
    }

    if (failures == 0) {
        puts("SCHED_PRIORITY_TESTS_PASSED");
        return 0;
    }
    return 1;
}
