cmake_minimum_required(VERSION 3.10)

if (APPLE AND EXISTS "/opt/homebrew")
	# Ensure arm64 target on Apple Silicon to match Homebrew libraries.
	set(CMAKE_APPLE_SILICON_PROCESSOR "arm64")
	set(CMAKE_OSX_ARCHITECTURES "arm64" CACHE STRING "Build architecture for macOS" FORCE)
endif()

project(Walk)

# ==========================================
# Eigen3 Include Directories for various OS
# ==========================================
include_directories(/usr/include/eigen3)          # Standard Linux (Ubuntu, etc.)
include_directories(/usr/local/include/eigen3)    # Intel Mac
include_directories(/opt/homebrew/include/eigen3) # Apple Silicon Mac (M1/M2/M3)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_BUILD_TYPE Release)

find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenGL REQUIRED)
find_package(glfw3 REQUIRED)

include_directories(${EIGEN3_INCLUDE_DIR} ${OpenCV_INCLUDE_DIRS})

# Build the pose solver and CPU renderer only once for both controllers.
add_library(walk_core Walk.cpp rasterizer.cpp Triangle.cpp Model.cpp robert.cpp)
target_include_directories(walk_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})
target_link_libraries(walk_core PUBLIC glfw OpenGL::GL Eigen3::Eigen ${OpenCV_LIBRARIES})

foreach(demo task1 task2)
    add_executable(${demo} ${demo}.cpp)
    target_link_libraries(${demo} PRIVATE walk_core)
endforeach()

include(CTest)
if(BUILD_TESTING)
    add_executable(geometry_tests tests/geometry.cpp)
    target_link_libraries(geometry_tests PRIVATE walk_core)
    add_test(NAME joint_sphere COMMAND geometry_tests sphere)
    add_test(NAME shared_edges COMMAND geometry_tests edges)
    add_executable(animation_tests tests/animation.cpp)
    target_link_libraries(animation_tests PRIVATE walk_core)
    add_test(NAME animated_frames COMMAND animation_tests)
endif()
