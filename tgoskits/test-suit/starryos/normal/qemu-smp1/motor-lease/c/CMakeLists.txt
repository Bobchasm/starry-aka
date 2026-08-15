cmake_minimum_required(VERSION 3.16)
project(test-motor-lease C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS ON)
set(THREADS_PREFER_PTHREAD_FLAG ON)

find_package(Threads REQUIRED)

add_executable(test-motor-lease src/main.c)
target_compile_options(test-motor-lease PRIVATE -Wall -Wextra -Werror)
target_link_libraries(test-motor-lease PRIVATE Threads::Threads)

install(TARGETS test-motor-lease RUNTIME DESTINATION usr/bin)
