#include "physics/PhysicsWorld.h"

#include <algorithm>
#include <unordered_map>

#include "physics/Aabb.h"
#include "physics/Ccd.h"
#include "physics/ConstraintSolver.h"
#include "physics/ContactSolver.h"
#include "physics/Math.h"
#include "physics/NarrowPhase.h"
#include "physics/Shape.h"

namespace physics {

namespace {

Aabb ComputeAabb(const Shape& shape, const Vec2& position, float rotation) {
    switch (shape.type) {
    case ShapeType::Circle: {
        Vec2 center = position + shape.localCenter;
        Vec2 r{shape.radius, shape.radius};
        return Aabb{center - r, center + r};
    }
    case ShapeType::Box: {
        Rot rot = Rot::FromAngle(rotation);
        Vec2 he = shape.halfExtents;
        Vec2 localCenter = shape.localCenter;

        Vec2 absAxisX{std::fabs(rot.c), std::fabs(rot.s)};
        Vec2 absAxisY{std::fabs(-rot.s), std::fabs(rot.c)};
        Vec2 worldExtents{
            absAxisX.x * he.x + absAxisY.x * he.y,
            absAxisX.y * he.x + absAxisY.y * he.y
        };

        Vec2 center = position + rot.Rotate(localCenter);
        return Aabb{center - worldExtents, center + worldExtents};
    }
    default:
        return Aabb{position, position};
    }
}

void UpdateAabbs(BodyStorage& bodies) {
    const size_t count = bodies.Size();
    for (size_t i = 0; i < count; ++i) {
        if (!bodies.IsAliveIndex(static_cast<uint32_t>(i))) {
            continue;
        }
        bodies.Bounds(static_cast<uint32_t>(i)) = ComputeAabb(
            bodies.ShapeAt(static_cast<uint32_t>(i)),
            bodies.Position(static_cast<uint32_t>(i)),
            bodies.Rotation(static_cast<uint32_t>(i))
        );
    }
}

void ApplyForces(BodyStorage& bodies, const StepConfig& config) {
    const size_t count = bodies.Size();
    for (size_t i = 0; i < count; ++i) {
        if (!bodies.IsAliveIndex(static_cast<uint32_t>(i))) {
            continue;
        }
        if (bodies.Type(static_cast<uint32_t>(i)) != BodyType::Dynamic) {
            continue;
        }

        Vec2& v = bodies.LinearVelocity(static_cast<uint32_t>(i));
        float& w = bodies.AngularVelocity(static_cast<uint32_t>(i));
        Vec2& force = bodies.Force(static_cast<uint32_t>(i));
        float torque = bodies.Torque(static_cast<uint32_t>(i));

        float invMass = bodies.InvMass(static_cast<uint32_t>(i));
        float invInertia = bodies.InvInertia(static_cast<uint32_t>(i));

        Vec2 accel = config.gravity + invMass * force;
        v += accel * config.dt;
        w += torque * invInertia * config.dt;

        force = Vec2{0.0f, 0.0f};
        bodies.Torque(static_cast<uint32_t>(i)) = 0.0f;
    }
}

void IntegratePositions(BodyStorage& bodies, float dt) {
    const size_t count = bodies.Size();
    for (size_t i = 0; i < count; ++i) {
        uint32_t index = static_cast<uint32_t>(i);
        if (!bodies.IsAliveIndex(index)) {
            continue;
        }
        // Dynamic bodies respond to forces; kinematic bodies move under their
        // own prescribed velocity. Static bodies never move.
        if (bodies.Type(index) == BodyType::Static) {
            continue;
        }
        bodies.Position(index) += bodies.LinearVelocity(index) * dt;
        bodies.Rotation(index) += bodies.AngularVelocity(index) * dt;
    }
}

struct CachedContact {
    ContactPoint points[2]{};
    int pointCount = 0;
};

using ContactCache = std::unordered_map<uint64_t, CachedContact>;

uint64_t PairKey(uint32_t a, uint32_t b) {
    uint32_t lo = std::min(a, b);
    uint32_t hi = std::max(a, b);
    return (static_cast<uint64_t>(lo) << 32) | hi;
}

void BuildContacts(const BodyStorage& bodies, const std::vector<PotentialPair>& pairs, const ContactCache& cache, std::vector<ContactManifold>& contacts) {
    contacts.clear();
    contacts.reserve(pairs.size());

    for (const PotentialPair& pair : pairs) {
        if (!bodies.IsAliveIndex(pair.a) || !bodies.IsAliveIndex(pair.b)) {
            continue;
        }
        if (bodies.Type(pair.a) != BodyType::Dynamic && bodies.Type(pair.b) != BodyType::Dynamic) {
            continue;
        }

        ContactManifold manifold{};
        if (ComputeManifold(pair.a, pair.b, bodies, manifold)) {
            auto found = cache.find(PairKey(pair.a, pair.b));
            if (found != cache.end()) {
                // Warm-start by matching each new contact point to the closest
                // cached point. Clip-generated points can change order between
                // steps, so index-based matching would transfer impulses to the
                // wrong point and inject spurious torque (toppling stacks).
                const CachedContact& cached = found->second;
                for (int p = 0; p < manifold.pointCount; ++p) {
                    float bestDistSq = FLT_MAX;
                    int bestMatch = -1;
                    for (int q = 0; q < cached.pointCount; ++q) {
                        Vec2 d = manifold.points[p].position - cached.points[q].position;
                        float distSq = LengthSq(d);
                        if (distSq < bestDistSq) {
                            bestDistSq = distSq;
                            bestMatch = q;
                        }
                    }
                    if (bestMatch >= 0) {
                        manifold.points[p].normalImpulse = cached.points[bestMatch].normalImpulse;
                        manifold.points[p].tangentImpulse = cached.points[bestMatch].tangentImpulse;
                    }
                }
            }
            contacts.push_back(manifold);
        }
    }
}

} // namespace

BodyHandle PhysicsWorld::CreateBody(const BodyDef& def) {
    return m_bodies.CreateBody(def);
}

void PhysicsWorld::DestroyBody(BodyHandle handle) {
    m_bodies.DestroyBody(handle);
}

DistanceJoint PhysicsWorld::CreateDistanceJoint(BodyHandle a, BodyHandle b, float restLength, float stiffness, float damping) {
    DistanceJoint joint{};
    joint.a = a;
    joint.b = b;
    joint.stiffness = stiffness;
    joint.damping = damping;

    if (m_bodies.IsAlive(a) && m_bodies.IsAlive(b)) {
        Vec2 worldA = m_bodies.Position(a.index);
        Vec2 worldB = m_bodies.Position(b.index);
        joint.restLength = restLength > 0.0f ? restLength : Length(worldB - worldA);
        joint.localAnchorA = Rot::FromAngle(m_bodies.Rotation(a.index)).Unrotate(Vec2{0.0f, 0.0f});
        joint.localAnchorB = Rot::FromAngle(m_bodies.Rotation(b.index)).Unrotate(Vec2{0.0f, 0.0f});
    }

    m_distanceJoints.push_back(joint);
    return joint;
}

FixedJoint PhysicsWorld::CreateFixedJoint(BodyHandle a, BodyHandle b, const Vec2& anchorWorld) {
    FixedJoint joint{};
    joint.a = a;
    joint.b = b;

    if (m_bodies.IsAlive(a) && m_bodies.IsAlive(b)) {
        Rot rotA = Rot::FromAngle(m_bodies.Rotation(a.index));
        Rot rotB = Rot::FromAngle(m_bodies.Rotation(b.index));
        joint.localAnchorA = rotA.Unrotate(anchorWorld - m_bodies.Position(a.index));
        joint.localAnchorB = rotB.Unrotate(anchorWorld - m_bodies.Position(b.index));
        joint.restAngle = m_bodies.Rotation(b.index) - m_bodies.Rotation(a.index);
    }

    m_fixedJoints.push_back(joint);
    return joint;
}

void PhysicsWorld::Step(const StepConfig& config) {
    UpdateAabbs(m_bodies);

    ContactCache cache;
    cache.reserve(m_contacts.size());
    for (const ContactManifold& contact : m_contacts) {
        if (contact.pointCount > 0) {
            CachedContact cached{};
            cached.pointCount = contact.pointCount;
            for (int p = 0; p < contact.pointCount; ++p) {
                cached.points[p] = contact.points[p];
            }
            cache.emplace(PairKey(contact.a.index, contact.b.index), cached);
        }
    }

    m_broadPhase.Build(m_bodies);
    m_broadPhase.QueryPairs(m_pairs);
    BuildContacts(m_bodies, m_pairs, cache, m_contacts);

    ApplyForces(m_bodies, config);
    SolveVelocityConstraints(m_bodies, config, m_contacts);
    SolveJointVelocity(m_bodies, config, m_distanceJoints, m_fixedJoints);

    float toi = ComputeMinToi(m_bodies, m_pairs, config.dt, config.ccdThreshold);
    if (toi < 1.0f) {
        float dtToi = config.dt * toi;
        float dtRemaining = config.dt - dtToi;

        IntegratePositions(m_bodies, dtToi);
        UpdateAabbs(m_bodies);
        m_broadPhase.Build(m_bodies);
        m_broadPhase.QueryPairs(m_pairs);
        BuildContacts(m_bodies, m_pairs, cache, m_contacts);
        SolvePositionConstraints(m_bodies, config, m_contacts);
        SolveJointPosition(m_bodies, config, m_distanceJoints, m_fixedJoints);

        IntegratePositions(m_bodies, dtRemaining);
    } else {
        IntegratePositions(m_bodies, config.dt);
        UpdateAabbs(m_bodies);
        m_broadPhase.Build(m_bodies);
        m_broadPhase.QueryPairs(m_pairs);
        BuildContacts(m_bodies, m_pairs, cache, m_contacts);
        SolvePositionConstraints(m_bodies, config, m_contacts);
        SolveJointPosition(m_bodies, config, m_distanceJoints, m_fixedJoints);
    }

    UpdateAabbs(m_bodies);
}

void PhysicsWorld::GetBroadphaseDebugNodes(std::vector<Bvh::DebugNode>& outNodes) const {
    m_broadPhase.GetDebugNodes(outNodes);
}

} // namespace physics
