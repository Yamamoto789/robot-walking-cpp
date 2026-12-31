# Robot Walking

This is a C++ software-rasterized robot demo. It renders a hierarchical mecha-style character with Phong shading and displays the framebuffer in a real-time GLFW window.

This robot demo began as a group project for a university computer graphics course.

## Features

- Hierarchical robot model built from primitive parts
- Mecha-inspired head, torso, waist, backpack, skirt armor, limb armor, and joint details
- Procedural walk with arm swing, leg motion, knee bending, and waist rotation
- Keyboard-controlled movement in the scene
- Software rasterization with Phong shading
- Real-time display through GLFW

The [code audit](AUDIT.md) documents the rendering pipeline, fixes and performance measurements in Traditional Chinese.

## Credits and permissions

The [MIT license](LICENSE) includes the original copyright notice.
Keep that notice with copies of the software and check the terms for
any teaching materials separately before sharing them.

## Dependencies

### Ubuntu / Debian

```bash
sudo apt update
sudo apt install -y build-essential cmake libopencv-dev libeigen3-dev libgl1-mesa-dev libglfw3-dev
```

### macOS (Homebrew)

```bash
brew install cmake opencv eigen glfw
```

## Build

From the project root:

```bash
cmake -S . -B build
cmake --build build
```

## Run

Choose the automatic walk or control the robot with the keyboard.

```bash
./build/task1  # Follow a fixed route
./build/task2  # Walk with the keyboard
```

## Keyboard controls

- `W`: move forward
- `S`: move backward
- `A`: move left
- `D`: move right
- `Esc`: close the window
- `Shift`: faster movement

## Tests and CPU benchmark

Both controllers share [Walk.cpp](Walk.cpp). With the default CMake configuration
run these commands from the project root after building.

```sh
ctest --test-dir build --output-on-failure
./build/animation_tests --benchmark
```

The headless tests exercise pole topology, shared-edge coverage and animation.
The benchmark warms up five frames and reports the mean CPU time for 30 frames
at a fixed pose. Window presentation and input processing are excluded.
