#include "physics/NarrowPhase.h"

#include <algorithm>
#include <cfloat>
#include <cmath>

#include "physics/Math.h"
#include "physics/Shape.h"

namespace physics {

namespace {

struct BoxData {
    Vec2 center{};
    Vec2 halfExtents{};
    Rot rot{};
};

Vec2 ClampVec(const Vec2& v, const Vec2& min, const Vec2& max) {
    return Vec2{std::max(min.x, std::min(max.x, v.x)), std::max(min.y, std::min(max.y, v.y))};
}

void ProjectBox(const BoxData& box, const Vec2& axis, float& outMin, float& outMax) {
    Vec2 axes[2] = {box.rot.Rotate(Vec2{1.0f, 0.0f}), box.rot.Rotate(Vec2{0.0f, 1.0f})};
    float center = Dot(box.center, axis);
    float radius = box.halfExtents.x * std::fabs(Dot(axes[0], axis)) +
        box.halfExtents.y * std::fabs(Dot(axes[1], axis));
    outMin = center - radius;
    outMax = center + radius;
}

Vec2 SupportPoint(const BoxData& box, const Vec2& dir) {
    Vec2 localDir = box.rot.Unrotate(dir);
    Vec2 localPoint{
        localDir.x >= 0.0f ? box.halfExtents.x : -box.halfExtents.x,
        localDir.y >= 0.0f ? box.halfExtents.y : -box.halfExtents.y
    };
    return box.center + box.rot.Rotate(localPoint);
}

bool CircleCircle(const Vec2& centerA, float radiusA, const Vec2& centerB, float radiusB, ContactManifold& outManifold) {
    Vec2 delta = centerB - centerA;
    float distSq = LengthSq(delta);
    float radiusSum = radiusA + radiusB;

    if (distSq > radiusSum * radiusSum) {
        return false;
    }

    float dist = std::sqrt(distSq);
    Vec2 normal = dist > FLT_EPSILON ? delta / dist : Vec2{1.0f, 0.0f};

    outManifold.normal = normal;
    outManifold.penetration = radiusSum - dist;
    outManifold.pointCount = 1;
    outManifold.points[0].position = centerA + normal * (radiusA - outManifold.penetration * 0.5f);
    outManifold.points[0].separation = -outManifold.penetration;
    return true;
}

bool CircleBox(const Vec2& circleCenter, float radius, const BoxData& box, ContactManifold& outManifold) {
    Vec2 localCenter = box.rot.Unrotate(circleCenter - box.center);
    Vec2 closest = ClampVec(localCenter, -box.halfExtents, box.halfExtents);
    Vec2 delta = localCenter - closest;
    float distSq = LengthSq(delta);

    if (distSq > radius * radius) {
        return false;
    }

    Vec2 normalLocal{0.0f, 1.0f};
    float penetration = 0.0f;
    if (distSq > FLT_EPSILON) {
        float dist = std::sqrt(distSq);
        normalLocal = delta / dist;
        penetration = radius - dist;
    } else {
        float dx = box.halfExtents.x - std::fabs(localCenter.x);
        float dy = box.halfExtents.y - std::fabs(localCenter.y);
        if (dx < dy) {
            normalLocal = Vec2{localCenter.x >= 0.0f ? 1.0f : -1.0f, 0.0f};
            penetration = radius + dx;
        } else {
            normalLocal = Vec2{0.0f, localCenter.y >= 0.0f ? 1.0f : -1.0f};
            penetration = radius + dy;
        }
    }

    Vec2 normal = box.rot.Rotate(normalLocal);
    Vec2 contact = box.center + box.rot.Rotate(closest);

    outManifold.normal = normal;
    outManifold.penetration = penetration;
    outManifold.pointCount = 1;
    outManifold.points[0].position = contact;
    outManifold.points[0].separation = -penetration;
    return true;
}

bool BoxBox(const BoxData& a, const BoxData& b, ContactManifold& outManifold) {
    Vec2 axes[4] = {
        a.rot.Rotate(Vec2{1.0f, 0.0f}),
        a.rot.Rotate(Vec2{0.0f, 1.0f}),
        b.rot.Rotate(Vec2{1.0f, 0.0f}),
        b.rot.Rotate(Vec2{0.0f, 1.0f})
    };

    float minOverlap = FLT_MAX;
    Vec2 bestAxis{1.0f, 0.0f};

    for (const Vec2& axis : axes) {
        Vec2 axisN = Normalize(axis);
        float minA, maxA, minB, maxB;
        ProjectBox(a, axisN, minA, maxA);
        ProjectBox(b, axisN, minB, maxB);

        float overlap = std::min(maxA, maxB) - std::max(minA, minB);
        if (overlap < 0.0f) {
            return false;
        }

        if (overlap < minOverlap) {
            minOverlap = overlap;
            bestAxis = axisN;
        }
    }

    Vec2 delta = b.center - a.center;
    if (Dot(delta, bestAxis) < 0.0f) {
        bestAxis = -1.0f * bestAxis;
    }

    Vec2 supportA = SupportPoint(a, bestAxis);
    Vec2 supportB = SupportPoint(b, -1.0f * bestAxis);

    outManifold.normal = bestAxis;
    outManifold.penetration = minOverlap;
    outManifold.pointCount = 1;
    outManifold.points[0].position = (supportA + supportB) * 0.5f;
    outManifold.points[0].separation = -minOverlap;
    return true;
}

} // namespace

bool ComputeManifold(uint32_t indexA, uint32_t indexB, const BodyStorage& bodies, ContactManifold& outManifold) {
    if (!bodies.IsAliveIndex(indexA) || !bodies.IsAliveIndex(indexB)) {
        return false;
    }

    const Shape& shapeA = bodies.ShapeAt(indexA);
    const Shape& shapeB = bodies.ShapeAt(indexB);
    Vec2 posA = bodies.Position(indexA);
    Vec2 posB = bodies.Position(indexB);
    float rotA = bodies.Rotation(indexA);
    float rotB = bodies.Rotation(indexB);

    outManifold.a = bodies.HandleFromIndex(indexA);
    outManifold.b = bodies.HandleFromIndex(indexB);

    if (shapeA.type == ShapeType::Circle && shapeB.type == ShapeType::Circle) {
        Vec2 centerA = posA + shapeA.localCenter;
        Vec2 centerB = posB + shapeB.localCenter;
        return CircleCircle(centerA, shapeA.radius, centerB, shapeB.radius, outManifold);
    }

    if (shapeA.type == ShapeType::Circle && shapeB.type == ShapeType::Box) {
        BoxData box{posB + Rot::FromAngle(rotB).Rotate(shapeB.localCenter), shapeB.halfExtents, Rot::FromAngle(rotB)};
        Vec2 center = posA + shapeA.localCenter;
        bool hit = CircleBox(center, shapeA.radius, box, outManifold);
        if (hit) {
            outManifold.normal = -1.0f * outManifold.normal;
        }
        return hit;
    }

    if (shapeA.type == ShapeType::Box && shapeB.type == ShapeType::Circle) {
        BoxData box{posA + Rot::FromAngle(rotA).Rotate(shapeA.localCenter), shapeA.halfExtents, Rot::FromAngle(rotA)};
        Vec2 center = posB + shapeB.localCenter;
        return CircleBox(center, shapeB.radius, box, outManifold);
    }

    if (shapeA.type == ShapeType::Box && shapeB.type == ShapeType::Box) {
        BoxData boxA{posA + Rot::FromAngle(rotA).Rotate(shapeA.localCenter), shapeA.halfExtents, Rot::FromAngle(rotA)};
        BoxData boxB{posB + Rot::FromAngle(rotB).Rotate(shapeB.localCenter), shapeB.halfExtents, Rot::FromAngle(rotB)};
        return BoxBox(boxA, boxB, outManifold);
    }

    return false;
}

} // namespace physics
