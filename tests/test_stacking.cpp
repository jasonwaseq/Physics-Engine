#include "physics/NarrowPhase.h"
#include "physics/PhysicsWorld.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

#include <cmath>
#include <vector>

using namespace physics;

namespace {

BodyHandle MakeGround(PhysicsWorld& world, float y) {
    BodyDef def;
    def.type = BodyType::Static;
    def.position = Vec2{0.0f, y};
    def.shape.type = ShapeType::Box;
    def.shape.halfExtents = Vec2{20.0f, 0.5f};
    return world.CreateBody(def);
}

BodyHandle MakeBox(PhysicsWorld& world, Vec2 position, float half = 0.5f) {
    BodyDef def;
    def.type = BodyType::Dynamic;
    def.position = position;
    def.shape.type = ShapeType::Box;
    def.shape.halfExtents = Vec2{half, half};
    return world.CreateBody(def);
}

} // namespace

TEST_CASE("Box-box generates a two point manifold for face contact", "[collision]") {
    BodyStorage bodies;

    BodyDef a;
    a.shape.type = ShapeType::Box;
    a.shape.halfExtents = Vec2{1.0f, 1.0f};
    a.position = Vec2{0.0f, 0.0f};

    BodyDef b;
    b.shape.type = ShapeType::Box;
    b.shape.halfExtents = Vec2{1.0f, 1.0f};
    b.position = Vec2{0.0f, 1.9f}; // stacked vertically -> face/face contact

    BodyHandle ha = bodies.CreateBody(a);
    BodyHandle hb = bodies.CreateBody(b);

    ContactManifold manifold{};
    bool hit = ComputeManifold(ha.index, hb.index, bodies, manifold);

    REQUIRE(hit);
    REQUIRE(manifold.pointCount == 2);
    // Normal should be (roughly) vertical and point from A to B (upward).
    REQUIRE(std::fabs(manifold.normal.x) == Catch::Approx(0.0f).margin(1e-3f));
    REQUIRE(manifold.normal.y == Catch::Approx(1.0f).margin(1e-3f));
}

TEST_CASE("A single box settles on the ground without sinking", "[stacking]") {
    PhysicsWorld world;
    MakeGround(world, 0.0f);
    BodyHandle box = MakeBox(world, Vec2{0.0f, 2.0f}); // resting height ~= 1.0

    StepConfig step;
    for (int i = 0; i < 240; ++i) {
        world.Step(step);
    }

    Vec2 pos = world.Bodies().Position(box.index);
    Vec2 vel = world.Bodies().LinearVelocity(box.index);

    // Box half-extent is 0.5, ground top is at 0.5, so resting center y ~= 1.0.
    REQUIRE(pos.y == Catch::Approx(1.0f).margin(0.05f));
    REQUIRE(std::fabs(pos.x) < 0.05f);
    REQUIRE(Length(vel) < 0.1f); // settled
}

TEST_CASE("A vertical stack of boxes stays upright and stable", "[stacking]") {
    PhysicsWorld world;
    MakeGround(world, 0.0f);

    constexpr int kCount = 5;
    std::vector<BodyHandle> boxes;
    for (int i = 0; i < kCount; ++i) {
        // Spawn with a small gap so they settle into a stack.
        boxes.push_back(MakeBox(world, Vec2{0.0f, 1.0f + static_cast<float>(i) * 1.02f}));
    }

    StepConfig step;
    for (int i = 0; i < 600; ++i) {
        world.Step(step);
    }

    for (int i = 0; i < kCount; ++i) {
        Vec2 pos = world.Bodies().Position(boxes[i].index);
        float rotation = world.Bodies().Rotation(boxes[i].index);
        Vec2 vel = world.Bodies().LinearVelocity(boxes[i].index);

        // No horizontal drift / toppling.
        REQUIRE(std::fabs(pos.x) < 0.25f);
        REQUIRE(std::fabs(rotation) < 0.2f);
        // The stack should rest in order without tunnelling through the ground.
        REQUIRE(pos.y > 0.5f);
        // Boxes should be (nearly) at rest.
        REQUIRE(Length(vel) < 0.5f);
    }

    // Verify the stack preserved its vertical ordering.
    for (int i = 1; i < kCount; ++i) {
        float below = world.Bodies().Position(boxes[i - 1].index).y;
        float above = world.Bodies().Position(boxes[i].index).y;
        REQUIRE(above > below);
    }
}

TEST_CASE("A resting box does not gain energy over time", "[stacking]") {
    PhysicsWorld world;
    MakeGround(world, 0.0f);
    BodyHandle box = MakeBox(world, Vec2{0.0f, 1.0f}); // already at rest height

    StepConfig step;
    for (int i = 0; i < 120; ++i) {
        world.Step(step);
    }

    float maxSpeed = 0.0f;
    for (int i = 0; i < 120; ++i) {
        world.Step(step);
        maxSpeed = std::max(maxSpeed, Length(world.Bodies().LinearVelocity(box.index)));
    }

    // With restitution gated below threshold there should be no bouncing.
    REQUIRE(maxSpeed < 0.2f);
}
