#include "physics/NarrowPhase.h"

#include <catch2/catch_test_macros.hpp>

using namespace physics;

TEST_CASE("Circle-circle manifold", "[collision]") {
    BodyStorage bodies;

    BodyDef a;
    a.shape.type = ShapeType::Circle;
    a.shape.radius = 1.0f;
    a.position = Vec2{0.0f, 0.0f};

    BodyDef b;
    b.shape.type = ShapeType::Circle;
    b.shape.radius = 1.0f;
    b.position = Vec2{1.5f, 0.0f};

    BodyHandle ha = bodies.CreateBody(a);
    BodyHandle hb = bodies.CreateBody(b);

    ContactManifold manifold{};
    bool hit = ComputeManifold(ha.index, hb.index, bodies, manifold);

    REQUIRE(hit);
    REQUIRE(manifold.penetration > 0.0f);
    REQUIRE(manifold.pointCount == 1);
}

TEST_CASE("Box-box manifold", "[collision]") {
    BodyStorage bodies;

    BodyDef a;
    a.shape.type = ShapeType::Box;
    a.shape.halfExtents = Vec2{1.0f, 1.0f};
    a.position = Vec2{0.0f, 0.0f};

    BodyDef b;
    b.shape.type = ShapeType::Box;
    b.shape.halfExtents = Vec2{1.0f, 1.0f};
    b.position = Vec2{1.5f, 0.0f};

    BodyHandle ha = bodies.CreateBody(a);
    BodyHandle hb = bodies.CreateBody(b);

    ContactManifold manifold{};
    bool hit = ComputeManifold(ha.index, hb.index, bodies, manifold);

    REQUIRE(hit);
    REQUIRE(manifold.penetration > 0.0f);
}

TEST_CASE("Circle-box manifold", "[collision]") {
    BodyStorage bodies;

    BodyDef box;
    box.shape.type = ShapeType::Box;
    box.shape.halfExtents = Vec2{1.0f, 1.0f};
    box.position = Vec2{0.0f, 0.0f};

    BodyDef circle;
    circle.shape.type = ShapeType::Circle;
    circle.shape.radius = 0.5f;
    circle.position = Vec2{1.2f, 0.0f};

    BodyHandle hb = bodies.CreateBody(box);
    BodyHandle hc = bodies.CreateBody(circle);

    ContactManifold manifold{};
    bool hit = ComputeManifold(hb.index, hc.index, bodies, manifold);

    REQUIRE(hit);
    REQUIRE(manifold.penetration > 0.0f);
}
