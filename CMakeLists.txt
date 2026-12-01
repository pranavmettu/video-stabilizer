cmake_minimum_required(VERSION 3.20)
project(video_stabilizer LANGUAGES CXX)

# Use the C++17 standard.
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

# Writes build/compile_commands.json so clangd (VS Code) knows our include paths.
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# Find OpenCV (installed by Homebrew). This sets OpenCV_INCLUDE_DIRS and OpenCV_LIBS.
find_package(OpenCV REQUIRED)

# Everything except main() goes into one library, so the program and the tests
# share the same compiled code.
add_library(stabilizer_core STATIC
    src/feature_tracker.cpp
    src/motion_estimator.cpp
    src/trajectory.cpp
    src/kalman.cpp
    src/frame_warper.cpp
    src/metrics.cpp
    src/video_motion.cpp
    src/evaluate.cpp
    src/live.cpp
)
target_include_directories(stabilizer_core PUBLIC src ${OpenCV_INCLUDE_DIRS})
target_link_libraries(stabilizer_core PUBLIC ${OpenCV_LIBS})

# Turn on helpful compiler warnings.
target_compile_options(stabilizer_core PRIVATE -Wall -Wextra)

# The command-line program: ./build/stabilize
add_executable(stabilize src/main.cpp)
target_link_libraries(stabilize PRIVATE stabilizer_core)
target_compile_options(stabilize PRIVATE -Wall -Wextra)

# Unit tests: run with  ctest --test-dir build --output-on-failure
enable_testing()
add_executable(test_stabilizer tests/test_stabilizer.cpp)
target_link_libraries(test_stabilizer PRIVATE stabilizer_core)
target_compile_options(test_stabilizer PRIVATE -Wall -Wextra)
add_test(NAME stabilizer_unit_tests COMMAND test_stabilizer)
