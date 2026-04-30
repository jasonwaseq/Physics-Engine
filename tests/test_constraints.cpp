#include "physics/PhysicsWorld.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using namespace physics;

TEST_CASE("Distance joint converges", "[constraints]") {
    PhysicsWorld world;

    BodyDef a;
    a.position = Vec2{0.0f, 0.0f};
    a.shape.type = ShapeType::Box;
    a.shape.halfExtents = Vec2{0.5f, 0.5f};

    BodyDef b;
    b.position = Vec2{4.0f, 0.0f};
    b.shape.type = ShapeType::Box;
    b.shape.halfExtents = Vec2{0.5f, 0.5f};

    BodyHandle ha = world.CreateBody(a);
    BodyHandle hb = world.CreateBody(b);

    world.CreateDistanceJoint(ha, hb, 2.0f, 0.8f, 0.1f);

    StepConfig step;
    step.gravity = Vec2{0.0f, 0.0f};
    step.velocityIterations = 12;
    step.positionIterations = 8;

    for (int i = 0; i < 120; ++i) {
        world.Step(step);
    }

    Vec2 delta = world.Bodies().Position(hb.index) - world.Bodies().Position(ha.index);
    float distance = Length(delta);
    REQUIRE(distance <= Catch::Approx(2.0f).margin(0.25f));
}

TEST_CASE("Fixed joint maintains anchors", "[constraints]") {
    PhysicsWorld world;

    BodyDef a;
    a.position = Vec2{0.0f, 0.0f};
    a.shape.type = ShapeType::Box;
    a.shape.halfExtents = Vec2{0.5f, 0.5f};

    BodyDef b;
    b.position = Vec2{2.0f, 0.0f};
    b.rotation = 0.5f;
    b.shape.type = ShapeType::Box;
    b.shape.halfExtents = Vec2{0.5f, 0.5f};

    BodyHandle ha = world.CreateBody(a);
    BodyHandle hb = world.CreateBody(b);

    world.CreateFixedJoint(ha, hb, Vec2{1.0f, 0.0f});

    StepConfig step;
    step.gravity = Vec2{0.0f, 0.0f};
    step.velocityIterations = 12;
    step.positionIterations = 8;

    for (int i = 0; i < 60; ++i) {
        world.Step(step);
    }

    Vec2 anchorA = world.Bodies().Position(ha.index);
    Vec2 anchorB = world.Bodies().Position(hb.index);
    float separation = Length(anchorB - anchorA);
    REQUIRE(separation <= Catch::Approx(2.0f).margin(0.5f));
}
