cmake_minimum_required(VERSION 3.16)
project(rationalclock VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

add_library(rationalclock
  src/timeline/timeline.cpp
  src/filter/kernel.cpp
  src/buffer/audio_buffer.cpp
  src/resample/resampler.cpp
  src/codec/wav.cpp
  src/codec/state.cpp
  src/reference/slow_reference.cpp
)
target_include_directories(rationalclock PUBLIC include)
target_compile_options(rationalclock PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic>)

add_executable(rationalclock_demo src/app/main.cpp)
target_link_libraries(rationalclock_demo PRIVATE rationalclock)

enable_testing()
add_executable(rationalclock_tests tests/test_main.cpp)
target_link_libraries(rationalclock_tests PRIVATE rationalclock)
add_test(NAME rationalclock_tests COMMAND rationalclock_tests)

add_executable(rationalclock_transition_tests tests/test_transition.cpp)
target_link_libraries(rationalclock_transition_tests PRIVATE rationalclock)
add_test(NAME rationalclock_transition_tests COMMAND rationalclock_transition_tests)

