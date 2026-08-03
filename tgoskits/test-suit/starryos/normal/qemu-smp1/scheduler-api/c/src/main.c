#define _GNU_SOURCE

#include <errno.h>
#include <sched.h>
#include <stdio.h>
#include <string.h>
#include <sys/syscall.h>
#include <sys/wait.h>
#include <unistd.h>

static int passed;
static int failed;

static long os_sched_getscheduler(pid_t pid)
{
    return syscall(SYS_sched_getscheduler, pid);
}

static long os_sched_setscheduler(pid_t pid, int policy,
                                  const struct sched_param *param)
{
    return syscall(SYS_sched_setscheduler, pid, policy, param);
}

static long os_sched_getparam(pid_t pid, struct sched_param *param)
{
    return syscall(SYS_sched_getparam, pid, param);
}

static long os_sched_setparam(pid_t pid, const struct sched_param *param)
{
    return syscall(SYS_sched_setparam, pid, param);
}

static long os_sched_get_priority_min(int policy)
{
    return syscall(SYS_sched_get_priority_min, policy);
}

static long os_sched_get_priority_max(int policy)
{
    return syscall(SYS_sched_get_priority_max, policy);
}

static void check_result(int condition, const char *message)
{
    if (condition) {
        printf("PASS: %s\n", message);
        passed++;
    } else {
        printf("FAIL: %s (errno=%d: %s)\n", message, errno, strerror(errno));
        failed++;
    }
}

static void check_errno(long result, int expected_errno, const char *message)
{
    check_result(result == -1 && errno == expected_errno, message);
}

static void test_defaults_and_bounds(void)
{
    struct sched_param param = {.sched_priority = -1};

    check_result(os_sched_getscheduler(0) == SCHED_OTHER,
                 "default policy is SCHED_OTHER");
    check_result(os_sched_getparam(0, &param) == 0 &&
                     param.sched_priority == 0,
                 "default priority is zero");

    check_result(os_sched_get_priority_min(SCHED_OTHER) == 0,
                 "SCHED_OTHER minimum priority is zero");
    check_result(os_sched_get_priority_max(SCHED_OTHER) == 0,
                 "SCHED_OTHER maximum priority is zero");
    check_result(os_sched_get_priority_min(SCHED_RR) == 1,
                 "SCHED_RR minimum priority is one");
    check_result(os_sched_get_priority_max(SCHED_RR) == 99,
                 "SCHED_RR maximum priority is 99");

    errno = 0;
    check_errno(os_sched_get_priority_min(12345), EINVAL,
                "unknown policy minimum returns EINVAL");
    errno = 0;
    check_errno(os_sched_get_priority_max(12345), EINVAL,
                "unknown policy maximum returns EINVAL");
}

static void test_pointer_and_pid_validation(void)
{
    struct sched_param param = {.sched_priority = 0};

    errno = 0;
    check_errno(syscall(SYS_sched_getparam, 0, NULL), EFAULT,
                "sched_getparam rejects a null pointer");
    errno = 0;
    check_errno(syscall(SYS_sched_setparam, 0, NULL), EFAULT,
                "sched_setparam rejects a null pointer");
    errno = 0;
    check_errno(syscall(SYS_sched_setscheduler, 0, SCHED_OTHER, NULL), EFAULT,
                "sched_setscheduler rejects a null pointer");

    errno = 0;
    check_errno(os_sched_getscheduler(-1), EINVAL,
                "negative pid returns EINVAL");
    errno = 0;
    check_errno(os_sched_getscheduler(999999), ESRCH,
                "unknown pid returns ESRCH");
    errno = 0;
    check_errno(os_sched_setscheduler(-1, SCHED_OTHER, &param), EINVAL,
                "setscheduler validates negative pid");
}

static void test_state_round_trip(void)
{
    struct sched_param param = {.sched_priority = 10};
    struct sched_param observed = {.sched_priority = -1};

    check_result(os_sched_setscheduler(0, SCHED_RR, &param) == 0,
                 "set current thread to SCHED_RR priority 10");
    check_result(os_sched_getscheduler(0) == SCHED_RR,
                 "read back SCHED_RR policy");
    check_result(os_sched_getparam(0, &observed) == 0 &&
                     observed.sched_priority == 10,
                 "read back SCHED_RR priority 10");

    param.sched_priority = 20;
    check_result(os_sched_setparam(0, &param) == 0,
                 "sched_setparam changes priority");
    observed.sched_priority = -1;
    check_result(os_sched_getparam(0, &observed) == 0 &&
                     observed.sched_priority == 20,
                 "read back changed priority 20");

    param.sched_priority = 0;
    errno = 0;
    check_errno(os_sched_setscheduler(0, SCHED_RR, &param), EINVAL,
                "SCHED_RR rejects priority zero");
    check_result(os_sched_getparam(0, &observed) == 0 &&
                     observed.sched_priority == 20,
                 "failed update leaves priority unchanged");

    param.sched_priority = 100;
    errno = 0;
    check_errno(os_sched_setparam(0, &param), EINVAL,
                "SCHED_RR rejects priority above 99");

    param.sched_priority = 1;
    errno = 0;
    check_errno(os_sched_setscheduler(0, SCHED_OTHER, &param), EINVAL,
                "SCHED_OTHER rejects nonzero priority");

    param.sched_priority = 1;
    errno = 0;
    check_errno(os_sched_setscheduler(0, SCHED_FIFO, &param), EINVAL,
                "unsupported SCHED_FIFO returns EINVAL");
}

static void test_fork_inheritance(void)
{
    struct sched_param param = {.sched_priority = 30};
    check_result(os_sched_setscheduler(0, SCHED_RR, &param) == 0,
                 "prepare inherited SCHED_RR state");

    pid_t child = fork();
    if (child == 0) {
        struct sched_param inherited = {.sched_priority = -1};
        int policy = os_sched_getscheduler(0);
        int result = os_sched_getparam(0, &inherited);
        _exit(policy == SCHED_RR && result == 0 &&
                      inherited.sched_priority == 30
                  ? 0
                  : 1);
    }

    int status = 0;
    check_result(child > 0 && waitpid(child, &status, 0) == child &&
                     WIFEXITED(status) && WEXITSTATUS(status) == 0,
                 "forked child inherits policy and priority");

    param.sched_priority = 0;
    check_result(os_sched_setscheduler(0, SCHED_OTHER, &param) == 0,
                 "restore SCHED_OTHER state");
}

static void test_unprivileged_realtime_permission(void)
{
    pid_t child = fork();
    if (child == 0) {
        struct sched_param param = {.sched_priority = 0};
        if (setuid(1000) != 0) {
            _exit(2);
        }
        if (os_sched_setscheduler(0, SCHED_OTHER, &param) != 0) {
            _exit(3);
        }

        param.sched_priority = 1;
        errno = 0;
        if (os_sched_setscheduler(0, SCHED_RR, &param) != -1 ||
            errno != EPERM) {
            _exit(4);
        }
        _exit(0);
    }

    int status = 0;
    check_result(child > 0 && waitpid(child, &status, 0) == child &&
                     WIFEXITED(status) && WEXITSTATUS(status) == 0,
                 "unprivileged thread cannot enter SCHED_RR");
}

int main(void)
{
    setbuf(stdout, NULL);
    puts("TEST START: scheduler syscall state and validation");

    test_defaults_and_bounds();
    test_pointer_and_pid_validation();
    test_state_round_trip();
    test_fork_inheritance();
    test_unprivileged_realtime_permission();

    printf("RESULT: %d passed, %d failed\n", passed, failed);
    if (failed == 0) {
        puts("SCHED_API_TESTS_PASSED");
        return 0;
    }
    return 1;
}
