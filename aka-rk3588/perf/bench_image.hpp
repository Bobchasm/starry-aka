#ifndef PERF_BENCH_IMAGE_HPP
#define PERF_BENCH_IMAGE_HPP

int cmd_bench_image(const char* prog, const char* model_path,
                    const char* image_path, int option_argc,
                    char** option_argv);
int cmd_bench_dir(const char* prog, const char* model_path,
                  const char* image_dir, int option_argc,
                  char** option_argv);

#endif // PERF_BENCH_IMAGE_HPP
