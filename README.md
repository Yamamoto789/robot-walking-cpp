# Robot Walking

Robot Walking pairs a **C++23 CPU rasterizer** with a **120 Hz motion controller**. Watch Model 07 plant a foot, brake from a sprint and pivot under load. The [WebGL viewer](https://yamamoto789.github.io/robot-walking-cpp/) lets you inspect the rig and replay eight animations.

[**Interactive demo**](https://yamamoto789.github.io/robot-walking-cpp/) · [Motion reel · 20 s](https://yamamoto789.github.io/robot-walking-cpp/docs/Model-and-Motion.mp4) · [Last Stand · 11 s](https://yamamoto789.github.io/robot-walking-cpp/docs/Last-Stand.mp4) · [Build and run](#build) · [Tests](#tests-and-cpu-benchmark)

[![Model inspection, walking, sprint, braking and pivot in the CPU renderer](docs/Model-and-Motion.gif)](https://yamamoto789.github.io/robot-walking-cpp/docs/Model-and-Motion.mp4)

The [1440 × 1440 recording](https://yamamoto789.github.io/robot-walking-cpp/docs/Model-and-Motion.mp4) runs at 30 fps and opens on the front quarter, helmet and backpack.
The first take shows armed walking, acceleration and braking. The second
shows an unarmed pivot. Both run the same 120 Hz controller and CPU
rasterizer as the interactive windows.

[Front](docs/front.png) · [Three-quarter](docs/three-quarter.png) · [Side](docs/side.png) · [Back](docs/back.png) · [Rear quarter](docs/rear-quarter.png) · [Sprint](docs/sprint.png) · [Helmet detail](docs/portrait.png)

[Download the rig with eight animations](docs/Model-07.glb?raw=true) · [Controls](#keyboard-controls) · [Failure replays](#failure-replays) · [Last Stand](#last-stand)

## Model and motion

The two native controllers, gallery, recording and WebGL viewer now use
[Model 07](docs/Model-07.glb). Its 96,598 triangles include 4,302 for the
rifle and shield. The source kit comes from [RaySensor](https://github.com/Yamamoto789/raysensor-cpp/tree/main/samples/model-07-rev6).
The [original rig](docs/Robot-Mechanics.glb) remains available for the
procedural builder, regression tests and downstream tools.

[The C++23 packer](tools/Bind.cpp) transforms the posed kit into joint-local geometry.
Shoulder shells, skirt hinges, knee fairings, wrist equipment and toe axes
follow their own drivers. The native viewer reads a build-local cache of
that same GLB, including colour, roughness/metalness and normal maps.
The controller keeps its original mass and drive parameters. Passive ground
contacts use the fitted mesh at the start of a fall. The cinematic release
uses the same head with the film's own coupler and projector.

- [Procedural solids](Primitives.cpp) generate beveled plates, tapered shells,
  wedges, hexagonal fittings and hollow turbine bells. Rounded sections with
  smooth corner normals shape the ear guards, cheeks and nape. Octagonal sections shape the chest,
  knees, calves and low wedge toes. The cross sections can shift independently in both horizontal directions.
  [The rig](robert.cpp) builds the two sides from mirrored part definitions.
  The current design uses four owner-supplied reference photos. The model
  uses procedural geometry throughout and does not load the photos.
- [The controller](Walk.cpp) solves two-link leg IK. Walking keeps a
  support foot planted. Sprinting adds a short ballistic flight and
  damped landing. The shoulder shells, backpack and skirt plates settle
  independently. Each skirt opens directly with its thigh to preserve
  clearance. To change heading, the robot gathers its feet and makes
  alternating pivot steps of up to 34 degrees per pair. The hip plane
  and shoe heading compensate for the rotating pelvis. A committed pair
  finishes before the next change of direction.
- [The studio](Studio.cpp) uses five surface finishes, three lights, a ground
  grid and soft analytic contact shadows. Painted surfaces reflect a
  diffused studio panel over a broad satin highlight. The walking view follows translation
  and smooths high-contrast edges. Paused views use four subpixel samples
  per pixel on the robot. A depth-based contact pass darkens panel seams
  in the inspection views. The static frame is reused until the view changes.

See [the audit](AUDIT.md) for tests, performance and limitations in Traditional Chinese.

## Credits and permissions

Robot Walking began as a group project for a university computer graphics course. After the course, the model, motion and lighting were redesigned with AI assistance.

The [MIT license](LICENSE) includes the original copyright notice.
Keep that notice with copies of the software and check the terms for
any teaching materials separately before sharing them.

## Dependencies

All native targets require **C++23**. [CMake](CMakeLists.txt) disables compiler extensions and requires the requested standard. On Apple Clang the build uses `-std=c++23`. The [audit](AUDIT.md) records the toolchains used for earlier benchmarks.

Use CMake 3.20 or later, Eigen (including its FFT module), GLFW, OpenGL and libpng 1.6. The build compiles [model07](tools/model07.cpp) and runs it to generate `model07.bin` from the GLB. The bundled nlohmann/json headers retain their [MIT notice](vendor/nlohmann/LICENSE.MIT). Keep the build directory available when running the executables.

### Ubuntu / Debian

```bash
sudo apt update
sudo apt install -y build-essential cmake libpng-dev libeigen3-dev libgl1-mesa-dev libglfw3-dev
```

### macOS (Homebrew)

```bash
brew install cmake eigen glfw libpng
```

OpenCV is optional. Only the legacy image texture helper uses it.

## Build

Run these commands from the project root.

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
ctest --test-dir build --output-on-failure
```

## Run

Choose the automatic walk or control the robot with the keyboard.

```bash
./build/modeling  # Model showcase on a fixed route
./build/motion  # Walk with the keyboard
```

## Heavy gait

The 7.037-unit neutral pose represents an 18 m machine. At that scale the
walk covers 11.5 km/h at 1.08 steps/s and the sprint covers 30.6 km/h at
1.93 steps/s. The rig uses Earth gravity for the 280 ms flight arc. Motion
is procedural, with support feedback from a 60-tonne lumped mass model.

Hold a direction through the 0.24 s weight transfer. Both speeds take about
1.9 s to reach 90% from rest. Releasing the keys at full sprint leaves
about 1.8 s and 7.6 m of travel before the body stops. The trailing foot
then finishes gathering. A reversal brakes along the original heading
before turning. From rest the head leads the chest and pelvis through a
quarter turn in about 2 s or a half turn in 3.9 s. The automatic route
uses the same braking distance to approach each target.

## Contact and balance

[Load estimation](Dynamics.cpp) assigns 19 t to the trunk, 6 t to the pack,
7 t to the pelvis and 2 t to the head. Each arm adds 3 t and each leg 10 t.
These are animation assumptions. A planted foot carries a share of the
vertical reaction, with short push-off and landing impulses. The ground
force and its lever arms give estimated external hip, knee and ankle
moments. The separate drive model below uses those reactions and the
accelerations of the moving links to estimate actuator demand.

The controller uses the last solved centre of mass and centre of pressure
to shift the pelvis and trim the waist. A loaded knee compresses further.
Both leg chains constrain pelvis height so the soles can stay level.
The studio emits a short dust puff at each significant touchdown. Its
position stays fixed on the floor while the machine moves on.

Press **L** in either window to inspect the load estimate. Cyan marks
the centre of mass and its ground projection. Amber marks support points
and the pressure centre. The window title shows left/right vertical force
in kN and joint moments in kN·m. Inspection works on paused frames too.
The GLB clips include the resulting joint motion. Studio dust, inspection
markers and numerical readings are viewer effects.

## Articulated dynamics and power

[Plant.cpp](Plant.cpp) follows 14 bodies with equivalent box inertias.
Six floating base coordinates, four hinges and nine ball joints give 37
degrees of freedom. Spatial Jacobians assemble the mass matrix and project
gravity, inertia, gyroscopic terms and foot reactions. A coupled forward
solve estimates deviations from the commanded gait under torque limits.
Damped tracking errors feed back into the arm, torso and pelvis pose.
Leg IK and the contact planner remain responsible for keeping feet planted.
The controller uses a speed governor and travel stops. A trip or loss of
support hands the current pose and momentum to the passive solver below.

- Press **G** to cycle hard deck, gravel, clay and saturated soil.
  Yield pressures are 900, 115, 55 and 55 kPa with 4.6 square metres of effective area per foot.
  A hardening model stores the last 16 contact patches. Surface changes
  clear the history. Track shading is a visual indication of settlement.
- Press **P** to toggle 100% and 25% electric drive capacity. Each drive
  has stall torque and constant power limits. Reported power is an
  unsigned mechanical demand envelope, without regeneration or thermal losses.
- Press **H** to stop or restart the hydraulic pump. Six cylinder assists
  share a 32 MPa initial charge, 34 MPa relief limit, leakage and a
  pressure dependent pump flow. Flow is allocated from a common accumulator.
  Pressure can persist after the pump stops. Press P and H for the
  ReducedPower scenario. The normal window title displays speed, pressure
  and settlement. L toggles the ground reaction diagnostics.

Run `./build/telemetry > plant.csv` for four 10-second input replays
at 120 Hz. The CSV records post-step values. Torque shortfall is a filtered
fraction. All masses, drive limits and ground constants are design
assumptions for a simulated machine, without physical calibration.

## Failure replays

![Left knee failure and saturated soil collapse, rendered side by side](docs/failures.gif)

On the left, the knee fairing detaches after the joint yields. On the right,
the ground gives way under the stance foot. Both runs use the same movement inputs.

Run `./build/telemetry --faults > faults.csv` to reproduce four 14-second
runs at 120 Hz. [Scenarios.hpp](Scenarios.hpp) applies the disturbance
at 3 seconds, after the same approach on a hard deck. The first affected
CSV sample is at 3.008333 s. Release of the movement input at 7 s is
scripted. In the live viewer, use a moving pose and press **R** between
trials to rebuild the rig and reset damage, fluid loss and terrain.

- **B** (Trip) adds a forward and angular disturbance. [Fall.cpp](Fall.cpp)
  takes over from gait tracking, solving for gravity, joint resistance,
  normal impulses and sliding friction against the floor until rest.
- **J** (SectionLoss) reduces the effective section of the left knee to
  5.5%. Six equivalent hollow sections at the hips, knees and ankles
  combine axial, bending and torsional loads from foot reactions.
  Damage grows above an assumed 460 MPa von Mises threshold. Complete
  loss releases support and detaches the left knee fairing.
- **V** (LineBreak) ruptures the left hydraulic branch. The shared rail
  loses fluid through an orifice until isolation after about 0.75 s.
  The pump can recharge the rail. Left leg assist remains unavailable
  and the governor limits travel even after pressure recovers.
- **G** three times from reset (Washout) selects saturated soil.
  Local bearing overload or excessive shear accumulates damage in each
  footprint. Full damage removes support. Ordinary compaction alone does
  not trigger a fall.

`failure` identifies the cause of passive motion (0 none, 1 trip, 2 member,
3 ground). Check `isolated` and `lost_L` independently for a line break.
`peak_impulse_kNs` tracks summed normal impulses above 20 kN·s in a single
physics step. Section loads and soil damage stop updating at handover.
### Contact and damage models

- During a fall, sphere chains on non-adjacent links generate pairs of
  equal and opposite impulses. The solver reports cumulative internal
  normal impulse separately from the peak external ground impulse.
- On left knee failure the guard and both tines separate as one light,
  spinning assembly. It bounces on the floor. The exporter writes its
  independent motion in the knee's frame to preserve the GLB hierarchy.
- [Mechanics.cpp](Mechanics.cpp) assembles four Euler–Bernoulli elements
  per joint insert, solves the clamped beam under an end moment and
  recovers bending stress and deflection. Axial and torsional stress
  use analytical section properties. The elastic modulus is 200 GPa.
- On clay and saturated soil, impacts from fallen armour compact an
  80 × 80 × 8 grid of 0.5 m cells. Load spreads with depth. Plastic strain
  changes local contact height and darkens compressed ground.

The last five fault CSV columns give the critical insert's elastic tip
deflection, accumulated internal impulse, panel displacement, compacted
volume and maximum new armour indentation. Footprint depth is separate.
These reduced models omit triangle-level self-contact, crack propagation,
debris recoil, pore flow and full continuum mechanics. Their assumed
parameters are for animation only and cannot validate machine safety.

## Last Stand

[<img src="docs/Last-Stand.png" width="640" alt="The headless robot braces and fires upward against a red sky">](https://yamamoto789.github.io/robot-walking-cpp/docs/Last-Stand.mp4)

[Watch the 11-second film with sound](https://yamamoto789.github.io/robot-walking-cpp/docs/Last-Stand.mp4) · [Download the animated GLB](docs/Model-07-Last-Stand.glb?raw=true) · [Full-resolution still](docs/Last-Stand.png)

Press **N** in the live viewer to eject the head. Its shell tumbles under
gravity while the lower body continues to respond to WASD and Shift.
Press **R** to rebuild the complete machine. Ejection is disabled after
the controller has already handed over to passive falling.

[LastStand.cpp](LastStand.cpp) choreographs a separate 11-second sequence.
After losing its head, the machine keeps walking, steps outward, braces
against recoil and fires vertically. The sequence uses the original
120 Hz walking controller with a separate display rig. The controller
retains its nominal inertia and mass. Helmet debris collides with the
floor only. The release impulse and firing recoil are art-directed.

Export this clip separately to keep the standard eight-clip file intact.
The GLB contains the moving helmet, rifle and emissive beam. The C++ film
renderer cuts between eight views of the same motion. The face insert
holds through impact, then a low camera follows the next footfall.
The torso snaps back on impact and the arms follow. As the robot braces,
the pelvis shifts over each support foot. The gun arm pauses for 0.36 s
between lifts. The elbow locks just before the shot, then the knees and
shoulder compress together. The GLB preserves the full 120 Hz timeline.

The [film renderer](last_stand.cpp) holds selected poses for two frames
at 30 fps, with single frames for separation and firing. It builds the
cliffs from fractured stone layers and shades the rocks and steel with
world-space streaks, cracks and chipped paint. The scenery, dust, fire,
camera cuts and sound are exclusive to the film.

[The sound generator](tools/stand_foley.cpp) synthesizes each motor, latch,
footfall and arc from oscillators and filtered noise. The mix drops
away before the shot at 8.4 seconds. A descending rotor sound and
progressively darker echoes follow the muzzle flash. There are no
sampled recordings or music in the film.

```sh
./build/export_model --last-stand --output Last-Stand.glb
./build/export_model --last-stand --check
```

The C++23 generator writes 11 seconds of 48 kHz stereo PCM16 audio. The
optional movie workflow needs FFmpeg for encoding and muxing. Use a binary-safe shell for the raw RGB stream. The three
arguments are first frame, exclusive end frame and render width in pixels.
The height is three quarters of the width. Use a multiple of eight.

```sh
./build/stand_foley effects.wav
./build/last_stand 0 330 1920 | ffmpeg -f rawvideo -framerate 30 -s 1920x1440 -pix_fmt rgb24 -i - -i effects.wav -vf scale=1440:1080:flags=lanczos -c:v libx264 -preset fast -crf 14 -pix_fmt yuv420p -c:a aac -b:a 192k -movflags +faststart Last-Stand.mp4
```

## Keyboard controls

- `W`: move forward
- `S`: move backward
- `A`: move left
- `D`: move right
- `Esc`: close the window
- `Shift`: faster movement
- `M`: fit or remove the rifle and shield before a fall
- `N`: eject head and retain control
- `R`: restore the original machine

In either window, press 1 for front, 2 for three-quarter, 3 for side or
4 for rear. Press 5 for a close view of the helmet and chest or 6 for a
rear three-quarter view. These keys freeze the pose and pause the controller.
Press 0 to resume. F toggles anti-aliasing.

## Export without opening a window

The showcase executable writes a 2048 × 2048 binary PPM using the same CPU
renderer. Choose a camera from 0 to 6. Omit the pose for a neutral stance.
Use a new path to avoid replacing an existing file.

```sh
./build/showcase 2 robot.ppm
./build/showcase 5 portrait.ppm
./build/showcase 6 rear-quarter.ppm
./build/showcase 3 stride.ppm walk
./build/showcase 2 sprint.ppm sprint --unarmed
```

To record the demo, pipe raw RGB frames to FFmpeg.
The renderer holds each inspection view for one second, then advances the
controller at 120 Hz and captures every fourth step. The pivot resets the
rig and keeps the camera orientation fixed.

```sh
./build/showcase --demo | ffmpeg -f rawvideo -framerate 30 -video_size 1440x1440 -pixel_format rgb24 -i - -c:v libx264 -pix_fmt yuv420p -crf 16 -movflags +faststart Model-and-Motion.mp4
```

The `--section-loss` and `--washout` modes emit 480 × 480 RGB24 streams
at 10 fps for the two failure replays.

## GLB export

To rebind an updated RaySensor **revision 6** inspection asset, use the
following commands with a fresh output directory. The controller files
provide the joint layout, the film props and the animation tracks. The kit
flag resimulates contact and separation using the fitted geometry. Replace
the two display files under `docs/` only after checking the results, then
rebuild to refresh the native cache.

```sh
./build/export_model --kit --motion --output gait.glb
./build/model07 --bind Inspection.glb gait.glb Model-07.glb
./build/export_model --kit --last-stand --output film.glb
./build/model07 --bind Inspection.glb film.glb Model-07-Last-Stand.glb
```

### Original procedural rig

Choose a new output path. The [native exporter](tools/Export.cpp)
preserves the local pivots and maps each named finish to
a glTF material. By default this exports the standing pose. Add
`--motion` for eight clips at 120 Hz. Trip, SectionLoss, LineBreak and Washout
last 14 seconds each. The four baseline clips last 10 seconds each.
Sprint and Pivot use the hard deck.
SoftGround and ReducedPower replay Sprint on clay and with reduced power,
respectively. Each clip includes root travel. Ground marks and the changing
soil surface are drawn by the C++ viewer. Frame the full path in a fixed-camera viewer.
Lighting and reflections depend on the viewer.

```sh
./build/export_model --output Robot-Walking.glb
./build/export_model --motion --output Robot-Motion.glb
./build/export_model --motion --check
```

Material and animation checks also run under CTest. To regenerate the CPU cache manually, run `./build/model07 --cache docs/Model-07.glb build/model07.bin`.

## Tests and CPU benchmark

Both controllers share [Walk.cpp](Walk.cpp). With the default CMake configuration
run these commands from the project root after building.

```sh
ctest --test-dir build --output-on-failure
./build/animation_tests --benchmark
```

Headless checks cover topology, joint spheres, shared edges, animated
frames, part visibility, skirt and ankle clearance, studio views and helmet
geometry, foot contact, pivoting, suspension, dynamics, failure replays,
beam deflection and soil compaction.
The suite also checks fitted tread contact, both equipment states, head and knee separation, GLB materials and the actual Pages animation channels.
The benchmark warms up five frames and reports the mean CPU time for 30 frames
at a fixed pose. Window presentation and input processing are excluded.

## GitHub Pages

GitHub Pages serves the repository root on `main`. The recorded frames come from
the C++ renderer. The interactive viewer uses Three.js with its own lighting
and loads the GLB on demand. It requires WebGL 2. The films and stills work
without WebGL.

Choose **Standard** for a single screen sample grid, **High** for a denser
canvas and a 1024² shadow map, or **Ultra** for up to 3× pixel density and a
2048² shadow map. The drawing buffer is capped at 5.5 megapixels. Use
**Equipment** to inspect the forearms and hands without the rifle and shield.
Quality changes affect WebGL only. The videos are pre-rendered.

The page serves its scripts and fonts locally. To rebuild the browser module
with Node.js, run the following commands from the repository root.

```sh
npm install --no-save --package-lock=false three@0.180.0 esbuild@0.25.10
npx esbuild site/exports.js --bundle --minify --format=esm --outfile=site/three.js
```

[Three.js](site/three-license.txt) · [Barlow Condensed](site/barlow-license.txt) · [IBM Plex Mono](site/plex-license.txt)
