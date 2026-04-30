#include "physics/ConstraintSolver.h"

#include <algorithm>
#include <cfloat>
#include <cmath>

#include "physics/Math.h"

namespace physics {

namespace {

Vec2 RotateAnchor(const BodyStorage& bodies, uint32_t index, const Vec2& localAnchor) {
    Rot rot = Rot::FromAngle(bodies.Rotation(index));
    return rot.Rotate(localAnchor);
}

} // namespace

void SolveJointVelocity(BodyStorage& bodies, const StepConfig& config, std::vector<DistanceJoint>& distanceJoints, std::vector<FixedJoint>& fixedJoints) {
    for (int iter = 0; iter < config.velocityIterations; ++iter) {
        for (const DistanceJoint& joint : distanceJoints) {
            if (!bodies.IsAlive(joint.a) || !bodies.IsAlive(joint.b)) {
                continue;
            }

            uint32_t indexA = joint.a.index;
            uint32_t indexB = joint.b.index;

            Vec2 ra = RotateAnchor(bodies, indexA, joint.localAnchorA);
            Vec2 rb = RotateAnchor(bodies, indexB, joint.localAnchorB);
            Vec2 pa = bodies.Position(indexA) + ra;
            Vec2 pb = bodies.Position(indexB) + rb;

            Vec2 delta = pb - pa;
            float length = Length(delta);
            if (length <= FLT_EPSILON) {
                continue;
            }
            Vec2 n = delta / length;

            Vec2 va = bodies.LinearVelocity(indexA) + Cross(bodies.AngularVelocity(indexA), ra);
            Vec2 vb = bodies.LinearVelocity(indexB) + Cross(bodies.AngularVelocity(indexB), rb);
            float relVel = Dot(vb - va, n);

            float invMassA = bodies.InvMass(indexA);
            float invMassB = bodies.InvMass(indexB);
            float invIA = bodies.InvInertia(indexA);
            float invIB = bodies.InvInertia(indexB);

            float rnA = Cross(ra, n);
            float rnB = Cross(rb, n);
            float k = invMassA + invMassB + invIA * rnA * rnA + invIB * rnB * rnB;
            if (k <= 0.0f) {
                continue;
            }

            float error = length - joint.restLength;
            float bias = (joint.stiffness / config.dt) * error;
            float impulse = -(relVel + bias + joint.damping * relVel) / k;

            Vec2 p = impulse * n;
            bodies.LinearVelocity(indexA) -= invMassA * p;
            bodies.AngularVelocity(indexA) -= invIA * Cross(ra, p);
            bodies.LinearVelocity(indexB) += invMassB * p;
            bodies.AngularVelocity(indexB) += invIB * Cross(rb, p);
        }

        for (const FixedJoint& joint : fixedJoints) {
            if (!bodies.IsAlive(joint.a) || !bodies.IsAlive(joint.b)) {
                continue;
            }

            uint32_t indexA = joint.a.index;
            uint32_t indexB = joint.b.index;

            Vec2 ra = RotateAnchor(bodies, indexA, joint.localAnchorA);
            Vec2 rb = RotateAnchor(bodies, indexB, joint.localAnchorB);
            Vec2 pa = bodies.Position(indexA) + ra;
            Vec2 pb = bodies.Position(indexB) + rb;

            Vec2 va = bodies.LinearVelocity(indexA) + Cross(bodies.AngularVelocity(indexA), ra);
            Vec2 vb = bodies.LinearVelocity(indexB) + Cross(bodies.AngularVelocity(indexB), rb);
            Vec2 rv = vb - va;

            float invMassA = bodies.InvMass(indexA);
            float invMassB = bodies.InvMass(indexB);
            float invIA = bodies.InvInertia(indexA);
            float invIB = bodies.InvInertia(indexB);

            float k11 = invMassA + invMassB + invIA * ra.y * ra.y + invIB * rb.y * rb.y;
            float k12 = -invIA * ra.x * ra.y - invIB * rb.x * rb.y;
            float k22 = invMassA + invMassB + invIA * ra.x * ra.x + invIB * rb.x * rb.x;
            float det = k11 * k22 - k12 * k12;
            if (std::fabs(det) < FLT_EPSILON) {
                continue;
            }
            float invDet = 1.0f / det;

            Vec2 impulse{
                -(k22 * rv.x - k12 * rv.y) * invDet,
                -(-k12 * rv.x + k11 * rv.y) * invDet
            };

            bodies.LinearVelocity(indexA) -= invMassA * impulse;
            bodies.AngularVelocity(indexA) -= invIA * Cross(ra, impulse);
            bodies.LinearVelocity(indexB) += invMassB * impulse;
            bodies.AngularVelocity(indexB) += invIB * Cross(rb, impulse);

            float invIAng = invIA + invIB;
            if (invIAng > 0.0f) {
                float impulseAngle = -(bodies.AngularVelocity(indexB) - bodies.AngularVelocity(indexA)) / invIAng;
                bodies.AngularVelocity(indexA) -= invIA * impulseAngle;
                bodies.AngularVelocity(indexB) += invIB * impulseAngle;
            }
        }
    }
}

void SolveJointPosition(BodyStorage& bodies, const StepConfig& config, std::vector<DistanceJoint>& distanceJoints, std::vector<FixedJoint>& fixedJoints) {
    for (int iter = 0; iter < config.positionIterations; ++iter) {
        for (const DistanceJoint& joint : distanceJoints) {
            if (!bodies.IsAlive(joint.a) || !bodies.IsAlive(joint.b)) {
                continue;
            }

            uint32_t indexA = joint.a.index;
            uint32_t indexB = joint.b.index;

            Vec2 ra = RotateAnchor(bodies, indexA, joint.localAnchorA);
            Vec2 rb = RotateAnchor(bodies, indexB, joint.localAnchorB);
            Vec2 pa = bodies.Position(indexA) + ra;
            Vec2 pb = bodies.Position(indexB) + rb;

            Vec2 delta = pb - pa;
            float length = Length(delta);
            if (length <= FLT_EPSILON) {
                continue;
            }
            Vec2 n = delta / length;

            float error = length - joint.restLength;
            float invMassA = bodies.InvMass(indexA);
            float invMassB = bodies.InvMass(indexB);
            float invMassSum = invMassA + invMassB;
            if (invMassSum <= 0.0f) {
                continue;
            }

            Vec2 correction = (joint.stiffness * error / invMassSum) * n;
            bodies.Position(indexA) += invMassA * correction;
            bodies.Position(indexB) -= invMassB * correction;
        }

        for (const FixedJoint& joint : fixedJoints) {
            if (!bodies.IsAlive(joint.a) || !bodies.IsAlive(joint.b)) {
                continue;
            }

            uint32_t indexA = joint.a.index;
            uint32_t indexB = joint.b.index;

            Vec2 ra = RotateAnchor(bodies, indexA, joint.localAnchorA);
            Vec2 rb = RotateAnchor(bodies, indexB, joint.localAnchorB);
            Vec2 pa = bodies.Position(indexA) + ra;
            Vec2 pb = bodies.Position(indexB) + rb;

            Vec2 error = pb - pa;
            float invMassA = bodies.InvMass(indexA);
            float invMassB = bodies.InvMass(indexB);
            float invMassSum = invMassA + invMassB;
            if (invMassSum > 0.0f) {
                Vec2 correction = (config.baumgarte / invMassSum) * error;
                bodies.Position(indexA) += invMassA * correction;
                bodies.Position(indexB) -= invMassB * correction;
            }

            float angleError = (bodies.Rotation(indexB) - bodies.Rotation(indexA)) - joint.restAngle;
            float invIA = bodies.InvInertia(indexA);
            float invIB = bodies.InvInertia(indexB);
            float invSum = invIA + invIB;
            if (invSum > 0.0f) {
                float correction = (config.baumgarte * angleError) / invSum;
                bodies.Rotation(indexA) += invIA * correction;
                bodies.Rotation(indexB) -= invIB * correction;
            }
        }
    }
}

} // namespace physics
