#pragma once

#include "physics/Math.h"

namespace physics {

enum class ShapeType : uint8_t {
    Circle = 0,
    Box = 1
};

struct Shape {
    ShapeType type = ShapeType::Circle;
    Vec2 localCenter{0.0f, 0.0f};
    float radius = 0.5f;
    Vec2 halfExtents{0.5f, 0.5f};
};

} // namespace physics
