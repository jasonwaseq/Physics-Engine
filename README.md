# Physics Engine

A small C++20 2D physics engine focused on rigid body simulation, collision detection, constraint solving, and simple visualization.

## Features

- Dynamic and static rigid bodies
- Circle and box shapes
- AABB generation and broadphase collision pairing
- BVH-based broadphase acceleration
- Narrowphase collision detection with contact manifolds
- Continuous collision detection support
- Contact resolution and constraint solving
- Distance and fixed joints
- Catch2 unit tests
- Optional SDL2/OpenGL demo application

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

The demo is an SDL2/OpenGL visualization of the simulation. It shows rigid bodies, contacts, and optional debug rendering for broadphase and collision data.

```powershell
.\build\Release\physics_demo.exe
```

If `physics_demo` is not generated, SDL2 was not found during CMake configure. Install SDL2 and re-run CMake with the correct toolchain or package path.
