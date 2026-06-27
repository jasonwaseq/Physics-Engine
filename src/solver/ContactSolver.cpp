#include "physics/ContactSolver.h"

#include <algorithm>

#include "physics/Math.h"

namespace physics {

namespace {

struct PointConstraint {
    Vec2 contact{0.0f, 0.0f};
    float separation = 0.0f;
    float normalMass = 0.0f;
    float tangentMass = 0.0f;
    float velocityBias = 0.0f; // restitution target (positive => bounce)
    float normalImpulse = 0.0f;
    float tangentImpulse = 0.0f;
    int pointIndex = 0;
};

struct ContactConstraint {
    uint32_t a = 0;
    uint32_t b = 0;
    size_t contactIndex = 0;
    Vec2 normal{0.0f, 1.0f};
    float friction = 0.0f;
    int pointCount = 0;
    PointConstraint points[2]{};
};

} // namespace

void SolveVelocityConstraints(BodyStorage& bodies, const StepConfig& config, std::vector<ContactManifold>& contacts) {
    std::vector<ContactConstraint> constraints;
    constraints.reserve(contacts.size());

    for (size_t i = 0; i < contacts.size(); ++i) {
        const ContactManifold& manifold = contacts[i];
        if (!bodies.IsAlive(manifold.a) || !bodies.IsAlive(manifold.b)) {
            continue;
        }
        if (manifold.pointCount <= 0) {
            continue;
        }

        uint32_t indexA = manifold.a.index;
        uint32_t indexB = manifold.b.index;
        float invMassA = bodies.InvMass(indexA);
        float invMassB = bodies.InvMass(indexB);
        float invIA = bodies.InvInertia(indexA);
        float invIB = bodies.InvInertia(indexB);

        if (invMassA + invMassB == 0.0f) {
            continue;
        }

        Vec2 normal = manifold.normal;
        Vec2 tangent = Perp(normal);

        ContactConstraint constraint{};
        constraint.a = indexA;
        constraint.b = indexB;
        constraint.contactIndex = i;
        constraint.normal = normal;
        constraint.friction = config.friction;
        constraint.pointCount = manifold.pointCount;

        for (int p = 0; p < manifold.pointCount; ++p) {
            const ContactPoint& cp = manifold.points[p];
            Vec2 ra = cp.position - bodies.Position(indexA);
            Vec2 rb = cp.position - bodies.Position(indexB);

            float rnA = Cross(ra, normal);
            float rnB = Cross(rb, normal);
            float kNormal = invMassA + invMassB + invIA * rnA * rnA + invIB * rnB * rnB;

            float rtA = Cross(ra, tangent);
            float rtB = Cross(rb, tangent);
            float kTangent = invMassA + invMassB + invIA * rtA * rtA + invIB * rtB * rtB;

            PointConstraint& point = constraint.points[p];
            point.contact = cp.position;
            point.separation = cp.separation;
            point.normalMass = (kNormal > 0.0f) ? 1.0f / kNormal : 0.0f;
            point.tangentMass = (kTangent > 0.0f) ? 1.0f / kTangent : 0.0f;
            point.normalImpulse = cp.normalImpulse;
            point.tangentImpulse = cp.tangentImpulse;
            point.pointIndex = p;

            // Restitution only kicks in above a threshold approach speed so
            // that resting contacts do not jitter.
            Vec2 va = bodies.LinearVelocity(indexA) + Cross(bodies.AngularVelocity(indexA), ra);
            Vec2 vb = bodies.LinearVelocity(indexB) + Cross(bodies.AngularVelocity(indexB), rb);
            float vn = Dot(vb - va, normal);
            point.velocityBias = (vn < -config.restitutionThreshold) ? -config.restitution * vn : 0.0f;
        }

        constraints.push_back(constraint);
    }

    // Warm start using the cached impulses from the previous step.
    for (const ContactConstraint& c : constraints) {
        Vec2 tangent = Perp(c.normal);
        for (int p = 0; p < c.pointCount; ++p) {
            const PointConstraint& point = c.points[p];
            Vec2 ra = point.contact - bodies.Position(c.a);
            Vec2 rb = point.contact - bodies.Position(c.b);
            Vec2 warmImpulse = point.normalImpulse * c.normal + point.tangentImpulse * tangent;
            bodies.LinearVelocity(c.a) -= bodies.InvMass(c.a) * warmImpulse;
            bodies.AngularVelocity(c.a) -= bodies.InvInertia(c.a) * Cross(ra, warmImpulse);
            bodies.LinearVelocity(c.b) += bodies.InvMass(c.b) * warmImpulse;
            bodies.AngularVelocity(c.b) += bodies.InvInertia(c.b) * Cross(rb, warmImpulse);
        }
    }

    const float invDt = (config.dt > 0.0f) ? 1.0f / config.dt : 0.0f;

    for (int iter = 0; iter < config.velocityIterations; ++iter) {
        for (ContactConstraint& c : constraints) {
            Vec2 tangent = Perp(c.normal);

            // Friction first (using the current normal impulse as the bound).
            for (int p = 0; p < c.pointCount; ++p) {
                PointConstraint& point = c.points[p];
                Vec2 ra = point.contact - bodies.Position(c.a);
                Vec2 rb = point.contact - bodies.Position(c.b);

                Vec2 va = bodies.LinearVelocity(c.a) + Cross(bodies.AngularVelocity(c.a), ra);
                Vec2 vb = bodies.LinearVelocity(c.b) + Cross(bodies.AngularVelocity(c.b), rb);
                Vec2 rv = vb - va;

                float vt = Dot(rv, tangent);
                float lambdaT = -point.tangentMass * vt;
                float maxFriction = c.friction * point.normalImpulse;
                float oldTangentImpulse = point.tangentImpulse;
                point.tangentImpulse = std::clamp(oldTangentImpulse + lambdaT, -maxFriction, maxFriction);
                lambdaT = point.tangentImpulse - oldTangentImpulse;

                Vec2 impulseT = lambdaT * tangent;
                bodies.LinearVelocity(c.a) -= bodies.InvMass(c.a) * impulseT;
                bodies.AngularVelocity(c.a) -= bodies.InvInertia(c.a) * Cross(ra, impulseT);
                bodies.LinearVelocity(c.b) += bodies.InvMass(c.b) * impulseT;
                bodies.AngularVelocity(c.b) += bodies.InvInertia(c.b) * Cross(rb, impulseT);
            }

            for (int p = 0; p < c.pointCount; ++p) {
                PointConstraint& point = c.points[p];
                Vec2 ra = point.contact - bodies.Position(c.a);
                Vec2 rb = point.contact - bodies.Position(c.b);

                Vec2 va = bodies.LinearVelocity(c.a) + Cross(bodies.AngularVelocity(c.a), ra);
                Vec2 vb = bodies.LinearVelocity(c.b) + Cross(bodies.AngularVelocity(c.b), rb);
                Vec2 rv = vb - va;

                float vn = Dot(rv, c.normal);
                // Baumgarte stabilisation: bleed penetration out through the
                // velocity constraint. Because the impulse is applied at the
                // contact point with full angular terms, this corrects both
                // linear penetration and rotational (per-corner) penetration,
                // which is what keeps stacks from slowly tilting and toppling.
                float penetration = -point.separation;
                float baumgarteBias = config.baumgarte * invDt * std::max(penetration - config.penetrationSlop, 0.0f);
                float bias = std::max(point.velocityBias, baumgarteBias);
                float lambdaN = point.normalMass * (bias - vn);
                float oldNormalImpulse = point.normalImpulse;
                point.normalImpulse = std::max(oldNormalImpulse + lambdaN, 0.0f);
                lambdaN = point.normalImpulse - oldNormalImpulse;

                Vec2 impulse = lambdaN * c.normal;
                bodies.LinearVelocity(c.a) -= bodies.InvMass(c.a) * impulse;
                bodies.AngularVelocity(c.a) -= bodies.InvInertia(c.a) * Cross(ra, impulse);
                bodies.LinearVelocity(c.b) += bodies.InvMass(c.b) * impulse;
                bodies.AngularVelocity(c.b) += bodies.InvInertia(c.b) * Cross(rb, impulse);
            }
        }
    }

    for (const ContactConstraint& c : constraints) {
        if (c.contactIndex >= contacts.size()) {
            continue;
        }
        ContactManifold& manifold = contacts[c.contactIndex];
        for (int p = 0; p < c.pointCount && p < manifold.pointCount; ++p) {
            manifold.points[p].normalImpulse = c.points[p].normalImpulse;
            manifold.points[p].tangentImpulse = c.points[p].tangentImpulse;
        }
    }
}

void SolvePositionConstraints(BodyStorage& bodies, const StepConfig& config, std::vector<ContactManifold>& contacts) {
    // Contact penetration is resolved through the Baumgarte bias inside the
    // velocity solver, which applies its impulses at the contact points with
    // full angular terms (correcting both translation and rotation). Running a
    // second, position-level projection here would double-correct and inject
    // energy, so this stage is intentionally left empty for contacts.
    (void)bodies;
    (void)config;
    (void)contacts;
}

} // namespace physics
