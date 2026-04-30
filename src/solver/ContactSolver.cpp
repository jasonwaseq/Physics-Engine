#include "physics/ContactSolver.h"

#include <algorithm>

#include "physics/Math.h"

namespace physics {

namespace {

struct ContactConstraint {
    uint32_t a = 0;
    uint32_t b = 0;
    size_t contactIndex = 0;
    Vec2 normal{0.0f, 1.0f};
    Vec2 contact{0.0f, 0.0f};
    float penetration = 0.0f;
    float normalMass = 0.0f;
    float tangentMass = 0.0f;
    float bias = 0.0f;
    float restitution = 0.0f;
    float friction = 0.0f;
    float normalImpulse = 0.0f;
    float tangentImpulse = 0.0f;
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

        uint32_t indexA = manifold.a.index;
        uint32_t indexB = manifold.b.index;
        float invMassA = bodies.InvMass(indexA);
        float invMassB = bodies.InvMass(indexB);
        float invIA = bodies.InvInertia(indexA);
        float invIB = bodies.InvInertia(indexB);

        if (invMassA + invMassB == 0.0f) {
            continue;
        }

        Vec2 contactPoint = manifold.points[0].position;
        Vec2 ra = contactPoint - bodies.Position(indexA);
        Vec2 rb = contactPoint - bodies.Position(indexB);
        Vec2 normal = manifold.normal;

        float rnA = Cross(ra, normal);
        float rnB = Cross(rb, normal);
        float kNormal = invMassA + invMassB + invIA * rnA * rnA + invIB * rnB * rnB;

        Vec2 tangent = Perp(normal);
        float rtA = Cross(ra, tangent);
        float rtB = Cross(rb, tangent);
        float kTangent = invMassA + invMassB + invIA * rtA * rtA + invIB * rtB * rtB;

        ContactConstraint constraint{};
        constraint.a = indexA;
        constraint.b = indexB;
        constraint.contactIndex = i;
        constraint.normal = normal;
        constraint.contact = contactPoint;
        constraint.penetration = manifold.penetration;
        constraint.normalMass = (kNormal > 0.0f) ? 1.0f / kNormal : 0.0f;
        constraint.tangentMass = (kTangent > 0.0f) ? 1.0f / kTangent : 0.0f;
        constraint.restitution = config.restitution;
        constraint.friction = config.friction;
        constraint.normalImpulse = manifold.points[0].normalImpulse;
        constraint.tangentImpulse = manifold.points[0].tangentImpulse;

        float slop = config.penetrationSlop;
        float correction = std::max(manifold.penetration - slop, 0.0f);
        constraint.bias = (config.baumgarte / config.dt) * correction;

        constraints.push_back(constraint);
    }

    for (const ContactConstraint& c : constraints) {
        Vec2 ra = c.contact - bodies.Position(c.a);
        Vec2 rb = c.contact - bodies.Position(c.b);
        Vec2 tangent = Perp(c.normal);

        Vec2 warmImpulse = c.normalImpulse * c.normal + c.tangentImpulse * tangent;
        bodies.LinearVelocity(c.a) -= bodies.InvMass(c.a) * warmImpulse;
        bodies.AngularVelocity(c.a) -= bodies.InvInertia(c.a) * Cross(ra, warmImpulse);
        bodies.LinearVelocity(c.b) += bodies.InvMass(c.b) * warmImpulse;
        bodies.AngularVelocity(c.b) += bodies.InvInertia(c.b) * Cross(rb, warmImpulse);
    }

    for (int iter = 0; iter < config.velocityIterations; ++iter) {
        for (ContactConstraint& c : constraints) {
            Vec2 ra = c.contact - bodies.Position(c.a);
            Vec2 rb = c.contact - bodies.Position(c.b);

            Vec2 va = bodies.LinearVelocity(c.a) + Cross(bodies.AngularVelocity(c.a), ra);
            Vec2 vb = bodies.LinearVelocity(c.b) + Cross(bodies.AngularVelocity(c.b), rb);
            Vec2 rv = vb - va;

            float vn = Dot(rv, c.normal);
            float lambdaN = c.normalMass * (-(1.0f + c.restitution) * vn + c.bias);
            float oldNormalImpulse = c.normalImpulse;
            c.normalImpulse = std::max(oldNormalImpulse + lambdaN, 0.0f);
            lambdaN = c.normalImpulse - oldNormalImpulse;

            Vec2 impulse = lambdaN * c.normal;
            bodies.LinearVelocity(c.a) -= bodies.InvMass(c.a) * impulse;
            bodies.AngularVelocity(c.a) -= bodies.InvInertia(c.a) * Cross(ra, impulse);
            bodies.LinearVelocity(c.b) += bodies.InvMass(c.b) * impulse;
            bodies.AngularVelocity(c.b) += bodies.InvInertia(c.b) * Cross(rb, impulse);

            Vec2 tangent = Perp(c.normal);
            float vt = Dot(rv, tangent);
            float lambdaT = -c.tangentMass * vt;
            float maxFriction = c.friction * c.normalImpulse;
            float oldTangentImpulse = c.tangentImpulse;
            c.tangentImpulse = std::clamp(oldTangentImpulse + lambdaT, -maxFriction, maxFriction);
            lambdaT = c.tangentImpulse - oldTangentImpulse;

            Vec2 impulseT = lambdaT * tangent;
            bodies.LinearVelocity(c.a) -= bodies.InvMass(c.a) * impulseT;
            bodies.AngularVelocity(c.a) -= bodies.InvInertia(c.a) * Cross(ra, impulseT);
            bodies.LinearVelocity(c.b) += bodies.InvMass(c.b) * impulseT;
            bodies.AngularVelocity(c.b) += bodies.InvInertia(c.b) * Cross(rb, impulseT);
        }
    }

    for (const ContactConstraint& c : constraints) {
        if (c.contactIndex >= contacts.size()) {
            continue;
        }
        contacts[c.contactIndex].points[0].normalImpulse = c.normalImpulse;
        contacts[c.contactIndex].points[0].tangentImpulse = c.tangentImpulse;
    }
}

void SolvePositionConstraints(BodyStorage& bodies, const StepConfig& config, std::vector<ContactManifold>& contacts) {
    for (int iter = 0; iter < config.positionIterations; ++iter) {
        for (const ContactManifold& manifold : contacts) {
            if (!bodies.IsAlive(manifold.a) || !bodies.IsAlive(manifold.b)) {
                continue;
            }

            uint32_t indexA = manifold.a.index;
            uint32_t indexB = manifold.b.index;
            float invMassA = bodies.InvMass(indexA);
            float invMassB = bodies.InvMass(indexB);
            float invMassSum = invMassA + invMassB;

            if (invMassSum == 0.0f) {
                continue;
            }

            float correctionMag = std::max(manifold.penetration - config.penetrationSlop, 0.0f);
            Vec2 correction = (config.baumgarte * correctionMag / invMassSum) * manifold.normal;

            bodies.Position(indexA) -= invMassA * correction;
            bodies.Position(indexB) += invMassB * correction;
        }
    }
}

} // namespace physics
