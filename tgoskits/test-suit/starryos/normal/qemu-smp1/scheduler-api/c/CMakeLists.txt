cmake_minimum_required(VERSION 3.20)
project(test-scheduler-api C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)

add_executable(test-scheduler-api src/main.c)
target_compile_options(test-scheduler-api PRIVATE -Wall -Wextra -Werror)

install(TARGETS test-scheduler-api RUNTIME DESTINATION usr/bin)
