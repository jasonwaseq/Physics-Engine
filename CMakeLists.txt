cmake_minimum_required(VERSION 3.24)
project(PhysicsEngine VERSION 0.1.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_DEMO "Build SDL2 demo" ON)
option(BUILD_TESTS "Build unit tests" ON)

add_library(physics STATIC
    src/broadphase/Bvh.cpp
    src/broadphase/BroadPhase.cpp
    src/ccd/Ccd.cpp
    src/narrowphase/Sat.cpp
    src/solver/ConstraintSolver.cpp
    src/solver/ContactSolver.cpp
    src/world/BodyStorage.cpp
    src/world/PhysicsWorld.cpp
)

target_include_directories(physics PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_definitions(physics PRIVATE PHYSICS_ENGINE_BUILD)

if (MSVC)
    target_compile_options(physics PRIVATE /W4 /permissive-)
else()
    target_compile_options(physics PRIVATE -Wall -Wextra -Wpedantic)
endif()

if (BUILD_TESTS)
    include(FetchContent)
    FetchContent_Declare(
        Catch2
        GIT_REPOSITORY https://github.com/catchorg/Catch2.git
        GIT_TAG v3.5.4
    )
    FetchContent_MakeAvailable(Catch2)

    enable_testing()
    add_executable(physics_tests
        tests/test_ccd.cpp
        tests/test_constraints.cpp
        tests/test_collision.cpp
        tests/test_math.cpp
        tests/test_stacking.cpp
    )
    target_link_libraries(physics_tests PRIVATE physics Catch2::Catch2WithMain)
    add_test(NAME physics_tests COMMAND physics_tests)
endif()

if (BUILD_DEMO)
    find_package(SDL2 CONFIG QUIET)
    if (SDL2_FOUND)
        find_package(OpenGL REQUIRED)
        add_executable(physics_demo
            examples/demo.cpp
        )
        target_link_libraries(physics_demo PRIVATE physics SDL2::SDL2 SDL2::SDL2main OpenGL::GL)
    else()
        message(WARNING "SDL2 not found; demo will not be built.")
    endif()
endif()
