#include "physics/BroadPhase.h"

namespace physics {

void BroadPhase::Build(const BodyStorage& bodies) {
    m_bvh.Build(bodies);
}

void BroadPhase::QueryPairs(std::vector<PotentialPair>& outPairs) const {
    m_bvh.QueryPairs(outPairs);
}

void BroadPhase::GetDebugNodes(std::vector<Bvh::DebugNode>& outNodes) const {
    m_bvh.GetDebugNodes(outNodes);
}

} // namespace physics
