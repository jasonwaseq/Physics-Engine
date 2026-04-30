#pragma once

#include <cstdint>
#include <vector>

#include "physics/Aabb.h"
#include "physics/BodyStorage.h"

namespace physics {

struct PotentialPair {
    uint32_t a = 0;
    uint32_t b = 0;
};

class Bvh {
public:
    struct DebugNode {
        Aabb bounds{};
        bool isLeaf = false;
        int bodyIndex = -1;
    };

    void Build(const BodyStorage& bodies);
    void QueryPairs(std::vector<PotentialPair>& outPairs) const;
    void GetDebugNodes(std::vector<DebugNode>& outNodes) const;

private:
    struct Node {
        Aabb bounds{};
        int left = -1;
        int right = -1;
        int bodyIndex = -1;

        bool IsLeaf() const { return bodyIndex >= 0; }
    };

    int BuildRecursive(const BodyStorage& bodies, std::vector<uint32_t>& indices, int start, int end);
    Aabb ComputeBounds(const BodyStorage& bodies, const std::vector<uint32_t>& indices, int start, int end) const;

    std::vector<Node> m_nodes;
    int m_root = -1;
};

} // namespace physics
