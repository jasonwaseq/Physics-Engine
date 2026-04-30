#pragma once

#include "physics/Math.h"
#include "physics/Types.h"

namespace physics {

struct ContactPoint {
    Vec2 position{0.0f, 0.0f};
    float separation = 0.0f;
    float normalImpulse = 0.0f;
    float tangentImpulse = 0.0f;
};

struct ContactManifold {
    BodyHandle a{};
    BodyHandle b{};
    Vec2 normal{0.0f, 1.0f};
    float penetration = 0.0f;
    ContactPoint points[2]{};
    int pointCount = 0;
};

} // namespace physics
