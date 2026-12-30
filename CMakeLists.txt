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

# Both programs link the same CPU renderer. Only the entry point chooses how to drive the
# pose.
add_executable(task1 task1.cpp rasterizer.hpp rasterizer.cpp global.hpp Triangle.hpp Triangle.cpp Texture.hpp Shader.hpp Model.hpp Model.cpp robert.hpp robert.cpp)
target_link_libraries(task1 glfw OpenGL::GL ${OpenCV_LIBRARIES})

add_executable(task2 task2.cpp rasterizer.hpp rasterizer.cpp global.hpp Triangle.hpp Triangle.cpp Texture.hpp Shader.hpp Model.hpp Model.cpp robert.hpp robert.cpp)
target_link_libraries(task2 glfw OpenGL::GL ${OpenCV_LIBRARIES})