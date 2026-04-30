#pragma once

#include <vector>

#include "physics/Bvh.h"

namespace physics {

class BroadPhase {
public:
    void Build(const BodyStorage& bodies);
    void QueryPairs(std::vector<PotentialPair>& outPairs) const;
    void GetDebugNodes(std::vector<Bvh::DebugNode>& outNodes) const;

private:
    Bvh m_bvh;
};

} // namespace physics
