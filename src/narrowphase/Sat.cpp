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

// Box vertices in CCW order: bottom-left, bottom-right, top-right, top-left.
void ComputeVertices(const BoxData& box, Vec2 out[4]) {
    Vec2 ex = box.rot.Rotate(Vec2{box.halfExtents.x, 0.0f});
    Vec2 ey = box.rot.Rotate(Vec2{0.0f, box.halfExtents.y});
    out[0] = box.center - ex - ey;
    out[1] = box.center + ex - ey;
    out[2] = box.center + ex + ey;
    out[3] = box.center - ex + ey;
}

struct FaceEdge {
    Vec2 a{};
    Vec2 b{};
    Vec2 normal{};
};

// Returns the edge of the box whose outward normal is most parallel to dir.
FaceEdge BestFace(const BoxData& box, const Vec2& dir) {
    Vec2 verts[4];
    ComputeVertices(box, verts);

    int best = 0;
    float bestDot = -FLT_MAX;
    Vec2 bestNormal{1.0f, 0.0f};
    for (int i = 0; i < 4; ++i) {
        Vec2 edge = verts[(i + 1) % 4] - verts[i];
        Vec2 normal = Normalize(Vec2{edge.y, -edge.x});
        float d = Dot(normal, dir);
        if (d > bestDot) {
            bestDot = d;
            best = i;
            bestNormal = normal;
        }
    }
    return FaceEdge{verts[best], verts[(best + 1) % 4], bestNormal};
}

// Clips segment endpoints to the half-space Dot(planeNormal, p) <= planeOffset.
int ClipSegment(Vec2 out[2], const Vec2 in[2], const Vec2& planeNormal, float planeOffset) {
    int count = 0;
    float d0 = Dot(planeNormal, in[0]) - planeOffset;
    float d1 = Dot(planeNormal, in[1]) - planeOffset;
    if (d0 <= 0.0f) out[count++] = in[0];
    if (d1 <= 0.0f) out[count++] = in[1];
    if (d0 * d1 < 0.0f && count < 2) {
        float t = d0 / (d0 - d1);
        out[count++] = in[0] + t * (in[1] - in[0]);
    }
    return count;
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
    int bestOwner = 0; // 0 = box A owns the axis, 1 = box B

    for (int i = 0; i < 4; ++i) {
        Vec2 axisN = Normalize(axes[i]);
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
            bestOwner = (i < 2) ? 0 : 1;
        }
    }

    // Orient the contact normal so it always points from A toward B.
    Vec2 delta = b.center - a.center;
    if (Dot(delta, bestAxis) < 0.0f) {
        bestAxis = -1.0f * bestAxis;
    }

    // The reference box owns the minimum-penetration axis; clip the incident
    // box's face against the reference face to obtain up to two contact points.
    const BoxData& reference = (bestOwner == 0) ? a : b;
    const BoxData& incident = (bestOwner == 0) ? b : a;
    Vec2 refDir = (bestOwner == 0) ? bestAxis : (-1.0f * bestAxis);

    FaceEdge refFace = BestFace(reference, refDir);
    FaceEdge incFace = BestFace(incident, -1.0f * refFace.normal);

    Vec2 refTangent = Normalize(refFace.b - refFace.a);
    Vec2 incidentPoints[2] = {incFace.a, incFace.b};

    Vec2 clipped[2];
    int count = ClipSegment(clipped, incidentPoints, -1.0f * refTangent, Dot(-1.0f * refTangent, refFace.a));
    if (count == 2) {
        Vec2 clipped2[2];
        count = ClipSegment(clipped2, clipped, refTangent, Dot(refTangent, refFace.b));
        if (count == 2) {
            clipped[0] = clipped2[0];
            clipped[1] = clipped2[1];
        }
    }

    outManifold.normal = bestAxis;
    outManifold.penetration = minOverlap;
    outManifold.pointCount = 0;

    if (count == 2) {
        float refOffset = Dot(refFace.normal, refFace.a);
        float maxPenetration = 0.0f;
        for (int i = 0; i < 2; ++i) {
            float separation = Dot(refFace.normal, clipped[i]) - refOffset;
            if (separation <= 0.0f) {
                ContactPoint& point = outManifold.points[outManifold.pointCount];
                point.position = clipped[i];
                point.separation = separation;
                point.normalImpulse = 0.0f;
                point.tangentImpulse = 0.0f;
                ++outManifold.pointCount;
                maxPenetration = std::max(maxPenetration, -separation);
            }
        }
        if (outManifold.pointCount > 0) {
            outManifold.penetration = maxPenetration;
            return true;
        }
    }

    // Fallback to a single representative contact point.
    Vec2 supportA = SupportPoint(a, bestAxis);
    Vec2 supportB = SupportPoint(b, -1.0f * bestAxis);
    outManifold.pointCount = 1;
    outManifold.points[0].position = (supportA + supportB) * 0.5f;
    outManifold.points[0].separation = -minOverlap;
    outManifold.points[0].normalImpulse = 0.0f;
    outManifold.points[0].tangentImpulse = 0.0f;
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
