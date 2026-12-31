# Robot Walking

A C++17 CPU rasterizer and procedural walking rig. This began as a group
project for a university computer graphics course. After the course, the
model, motion and lighting were redesigned with AI assistance.

![Three-quarter view of the articulated robot](docs/three-quarter.png)

[Front](docs/front.png) · [Side](docs/side.png) · [Back](docs/back.png) · [Sprint](docs/sprint.png)

## Model and motion

- [Procedural solids](Primitives.cpp) generate beveled plates, tapered shells,
  wedges, hexagonal fittings, cylinders and thrusters at their final dimensions.
  [The rig](robert.cpp) builds each side from the same part definitions.
- [The controller](Walk.cpp) solves two-link leg IK. Shoulder shells follow
  part of the arm swing, the knee guard bisects flexion, and each skirt plate
  opens as its thigh advances. Treads roll during swing and level at contact.
- [The studio](Studio.cpp) uses five surface finishes, three lights, a ground
  grid and soft analytic contact shadows. The walking view follows translation
  and smooths high-contrast edges. Paused views use four subpixel samples
  per pixel on the robot and reuse the static frame until the view changes.

See [the audit](AUDIT.md) for tests, performance and limitations in Traditional Chinese.

## Credits and permissions

The [MIT license](LICENSE) includes the original copyright notice.
Keep that notice with copies of the software and check the terms for
any teaching materials separately before sharing them.

## Dependencies

### Ubuntu / Debian

```bash
sudo apt update
sudo apt install -y build-essential cmake libeigen3-dev libgl1-mesa-dev libglfw3-dev
```

### macOS (Homebrew)

```bash
brew install cmake eigen glfw
```

OpenCV is optional. Only the legacy image texture helper uses it.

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

In either window, press 1 for front, 2 for three-quarter, 3 for side or
4 for rear. These keys freeze the current pose and pause the controller.
Press 0 to resume. F toggles anti-aliasing.

## Export without opening a window

The showcase executable writes a 700 × 700 binary PPM using the same CPU
renderer. Choose a camera from 0 to 4. Omit the pose for a neutral stance.
Use a new path to avoid replacing an existing file.

```sh
./build/showcase 2 robot.ppm
./build/showcase 3 stride.ppm walk
./build/showcase 2 sprint.ppm sprint
```

## Tests and CPU benchmark

Both controllers share [Walk.cpp](Walk.cpp). With the default CMake configuration
run these commands from the project root after building.

```sh
ctest --test-dir build --output-on-failure
./build/animation_tests --benchmark
```

Seven headless checks cover solid topology, joint spheres, shared edges,
animated frames, external part visibility, skirt clearance and studio views.
The benchmark warms up five frames and reports the mean CPU time for 30 frames
at a fixed pose. Window presentation and input processing are excluded.
