#include "physics/Ccd.h"

#include <catch2/catch_approx.hpp>
#include <catch2/catch_test_macros.hpp>

using namespace physics;

TEST_CASE("CCD computes time of impact", "[ccd]") {
    BodyStorage bodies;

    BodyDef a;
    a.shape.type = ShapeType::Box;
    a.shape.halfExtents = Vec2{0.5f, 0.5f};
    a.position = Vec2{0.0f, 0.0f};

    BodyDef b;
    b.shape.type = ShapeType::Box;
    b.shape.halfExtents = Vec2{0.5f, 0.5f};
    b.position = Vec2{5.0f, 0.0f};
    b.type = BodyType::Static;

    BodyHandle ha = bodies.CreateBody(a);
    BodyHandle hb = bodies.CreateBody(b);

    bodies.Bounds(ha.index) = Aabb{Vec2{0.0f, -0.5f}, Vec2{1.0f, 0.5f}};
    bodies.Bounds(hb.index) = Aabb{Vec2{5.0f, -0.5f}, Vec2{6.0f, 0.5f}};

    bodies.LinearVelocity(ha.index) = Vec2{10.0f, 0.0f};
    bodies.LinearVelocity(hb.index) = Vec2{0.0f, 0.0f};

    std::vector<PotentialPair> pairs;
    pairs.push_back(PotentialPair{ha.index, hb.index});

    float toi = ComputeMinToi(bodies, pairs, 1.0f, 1.0f);
    REQUIRE(toi == Catch::Approx(0.4f));
}
