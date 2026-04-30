#pragma once

#include "physics/Math.h"
#include "physics/Types.h"

namespace physics {

struct DistanceJoint {
    BodyHandle a{};
    BodyHandle b{};
    Vec2 localAnchorA{0.0f, 0.0f};
    Vec2 localAnchorB{0.0f, 0.0f};
    float restLength = 0.0f;
    float stiffness = 0.2f;
    float damping = 0.05f;
};

struct FixedJoint {
    BodyHandle a{};
    BodyHandle b{};
    Vec2 localAnchorA{0.0f, 0.0f};
    Vec2 localAnchorB{0.0f, 0.0f};
    float restAngle = 0.0f;
};

} // namespace physics
