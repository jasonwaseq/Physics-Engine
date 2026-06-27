# Physics Engine

A small C++20 2D physics engine focused on rigid body simulation, collision detection, constraint solving, and simple visualization.

## Features

- Dynamic, static, and kinematic rigid bodies
- Circle and box shapes with automatic mass/inertia
- AABB generation and broadphase collision pairing
- BVH-based broadphase acceleration
- Narrowphase collision detection with two-point box manifolds
  (reference/incident face clipping) for stable stacking
- Sequential-impulse contact solver with impulse warm starting and
  proximity-based contact matching
- Friction and threshold-gated restitution (no resting jitter)
- Baumgarte stabilisation applied at contact points so both linear and
  rotational penetration are corrected
- Continuous collision detection (conservative swept-AABB time of impact)
- Distance and fixed joints
- Catch2 unit tests (math, collision, constraints, CCD, stacking stability)
- SDL2/OpenGL interactive demo application

## Project Layout

```text
include/physics/   Public headers
src/               Engine implementation
tests/             Catch2 unit tests
examples/          SDL2/OpenGL demo
CMakeLists.txt     CMake build configuration
```

## Requirements

- CMake 3.24 or newer
- A C++20 compiler
- OpenGL development libraries for the demo
- SDL2 development package for the demo

Catch2 is fetched by CMake when tests are enabled.

On Windows, SDL2 can be installed with vcpkg:

```powershell
git clone https://github.com/microsoft/vcpkg.git C:\tmp\vcpkg
C:\tmp\vcpkg\bootstrap-vcpkg.bat -disableMetrics
C:\tmp\vcpkg\vcpkg.exe install sdl2:x64-windows
```

## Build

Configure and build the library and tests:

```powershell
cmake -S . -B build
cmake --build build --config Release
```

If SDL2 was installed with vcpkg, configure with the vcpkg toolchain so CMake can generate the demo target:

```powershell
cmake --fresh -S . -B build `
  -DCMAKE_TOOLCHAIN_FILE=C:/tmp/vcpkg/scripts/buildsystems/vcpkg.cmake `
  -DVCPKG_TARGET_TRIPLET=x64-windows
cmake --build build --target physics_demo --config Release
```

The demo executable is generated at:

```text
build/Release/physics_demo.exe
```

## Tests

Run the test suite after building:

```powershell
ctest --test-dir build -C Release
```

The tests cover math utilities, collision behavior, constraints, and continuous collision detection.

## Demo

The demo is an SDL2/OpenGL visualization that showcases the engine in a single
scene: a stable box pyramid and tower, dropping circles, friction ramps, a
distance-joint pendulum, a multi-link hanging chain, and a high-speed CCD
bullet. Filled, colour-coded shapes are drawn with contact points and normals,
and a HUD reports live statistics.

```powershell
.\build\Release\physics_demo.exe
```

### Controls

| Input | Action |
| --- | --- |
| Left click | Spawn a box at the cursor |
| Right click | Spawn a circle at the cursor |
| `B` | Fire a CCD bullet across the scene |
| `R` | Reset the scene |
| `Space` | Pause / resume |
| `S` | Toggle left-click spawn shape (box/circle) |
| `1` / `2` | Toggle AABB / BVH debug rendering |
| `3` / `4` | Toggle contact points / filled shapes |
| `Esc` | Quit |

### Headless screenshot

The demo can render a deterministic frame to a 24-bit BMP and exit, which is
useful for CI or documentation:

```powershell
.\build\Release\physics_demo.exe --screenshot frame.bmp --frames 90 [--aabb] [--bvh]
```

If `physics_demo` is not generated, SDL2 was not found during CMake configure. Install SDL2 and re-run CMake with the correct toolchain or package path.
