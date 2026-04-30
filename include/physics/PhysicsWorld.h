#pragma once

#include <vector>

#include "physics/BodyStorage.h"
#include "physics/BroadPhase.h"
#include "physics/Collision.h"
#include "physics/Constraints.h"
#include "physics/WorldConfig.h"

namespace physics {

class PhysicsWorld {
public:
    BodyHandle CreateBody(const BodyDef& def);
    void DestroyBody(BodyHandle handle);

    DistanceJoint CreateDistanceJoint(BodyHandle a, BodyHandle b, float restLength, float stiffness, float damping);
    FixedJoint CreateFixedJoint(BodyHandle a, BodyHandle b, const Vec2& anchorWorld);

    void Step(const StepConfig& config);

    BodyStorage& Bodies() { return m_bodies; }
    const BodyStorage& Bodies() const { return m_bodies; }
    const std::vector<ContactManifold>& Contacts() const { return m_contacts; }
    void GetBroadphaseDebugNodes(std::vector<Bvh::DebugNode>& outNodes) const;

private:
    BodyStorage m_bodies;
    BroadPhase m_broadPhase;
    std::vector<PotentialPair> m_pairs;
    std::vector<ContactManifold> m_contacts;
    std::vector<DistanceJoint> m_distanceJoints;
    std::vector<FixedJoint> m_fixedJoints;
};

} // namespace physics
