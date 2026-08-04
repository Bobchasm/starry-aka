#ifndef PERF_HARDWARE_BENCH_HPP
#define PERF_HARDWARE_BENCH_HPP

bool set_current_scheduler_priority(int requested_priority);

bool configure_current_scheduler(int requested_priority,
                                 int* observed_policy,
                                 int* observed_priority);

int cmd_bench_uvc(const char* prog, int uvc_index, int option_argc, char** option_argv);
int cmd_bench_motor(const char* prog, const char* uart_dev, int option_argc, char** option_argv);
int cmd_bench_arm(const char* prog, const char* arm_dev, const char* action,
                  int option_argc, char** option_argv);

#endif // PERF_HARDWARE_BENCH_HPP
