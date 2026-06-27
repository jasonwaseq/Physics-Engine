#pragma once

#include "physics/Math.h"

namespace physics {

struct StepConfig {
    float dt = 1.0f / 60.0f;
    Vec2 gravity{0.0f, -9.81f};
    int velocityIterations = 8;
    int positionIterations = 3;
    float ccdThreshold = 12.0f;
    float restitution = 0.1f;
    float restitutionThreshold = 1.0f;
    float friction = 0.5f;
    float baumgarte = 0.2f;
    float maxLinearCorrection = 0.2f;
    float penetrationSlop = 0.01f;
};

} // namespace physics
