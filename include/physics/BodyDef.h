#pragma once

#include "physics/Math.h"
#include "physics/Shape.h"
#include "physics/Types.h"

namespace physics {

struct BodyDef {
    BodyType type = BodyType::Dynamic;
    Vec2 position{0.0f, 0.0f};
    float rotation = 0.0f;
    Vec2 linearVelocity{0.0f, 0.0f};
    float angularVelocity = 0.0f;
    float mass = 1.0f;
    float inertia = 0.0f;
    bool fixedRotation = false;
    Shape shape{};
};

} // namespace physics
