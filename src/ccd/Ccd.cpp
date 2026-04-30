#include "physics/Ccd.h"

#include <algorithm>
#include <cfloat>
#include <cmath>

#include "physics/Math.h"

namespace physics {

namespace {

bool SweptAabb(const Aabb& a, const Aabb& b, const Vec2& relativeVelocity, float dt, float& outToi) {
    float entryX = -FLT_MAX;
    float exitX = FLT_MAX;
    if (std::fabs(relativeVelocity.x) < FLT_EPSILON) {
        if (a.max.x < b.min.x || a.min.x > b.max.x) {
            return false;
        }
    } else {
        float inv = 1.0f / relativeVelocity.x;
        float t1 = (b.min.x - a.max.x) * inv;
        float t2 = (b.max.x - a.min.x) * inv;
        entryX = std::min(t1, t2);
        exitX = std::max(t1, t2);
    }

    float entryY = -FLT_MAX;
    float exitY = FLT_MAX;
    if (std::fabs(relativeVelocity.y) < FLT_EPSILON) {
        if (a.max.y < b.min.y || a.min.y > b.max.y) {
            return false;
        }
    } else {
        float inv = 1.0f / relativeVelocity.y;
        float t1 = (b.min.y - a.max.y) * inv;
        float t2 = (b.max.y - a.min.y) * inv;
        entryY = std::min(t1, t2);
        exitY = std::max(t1, t2);
    }

    float entry = std::max(entryX, entryY);
    float exit = std::min(exitX, exitY);

    if (entry > exit) {
        return false;
    }

    if (exit < 0.0f) {
        return false;
    }

    if (entry > dt) {
        return false;
    }

    outToi = std::clamp(entry / dt, 0.0f, 1.0f);
    return true;
}

} // namespace

float ComputeMinToi(const BodyStorage& bodies, const std::vector<PotentialPair>& pairs, float dt, float speedThreshold) {
    float minToi = 1.0f;
    if (dt <= 0.0f || speedThreshold <= 0.0f) {
        return minToi;
    }

    for (const PotentialPair& pair : pairs) {
        if (!bodies.IsAliveIndex(pair.a) || !bodies.IsAliveIndex(pair.b)) {
            continue;
        }
        if (bodies.Type(pair.a) != BodyType::Dynamic && bodies.Type(pair.b) != BodyType::Dynamic) {
            continue;
        }

        Vec2 velA = bodies.LinearVelocity(pair.a);
        Vec2 velB = bodies.LinearVelocity(pair.b);
        Vec2 relVel = velA - velB;

        float speed = Length(relVel);
        if (speed * dt < speedThreshold) {
            continue;
        }

        float toi = 1.0f;
        if (SweptAabb(bodies.Bounds(pair.a), bodies.Bounds(pair.b), relVel, dt, toi)) {
            if (toi < minToi) {
                minToi = toi;
            }
        }
    }

    return minToi;
}

} // namespace physics
