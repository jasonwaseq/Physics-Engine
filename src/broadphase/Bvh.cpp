#include "physics/Bvh.h"

#include <algorithm>
#include <stack>

namespace physics {

namespace {

float AxisValue(const Vec2& v, int axis) {
    return axis == 0 ? v.x : v.y;
}

} // namespace

void Bvh::Build(const BodyStorage& bodies) {
    m_nodes.clear();
    m_root = -1;

    std::vector<uint32_t> indices;
    indices.reserve(bodies.Size());

    for (uint32_t i = 0; i < bodies.Size(); ++i) {
        if (!bodies.IsAliveIndex(i)) {
            continue;
        }
        indices.push_back(i);
    }

    if (indices.empty()) {
        return;
    }

    m_nodes.reserve(indices.size() * 2);
    m_root = BuildRecursive(bodies, indices, 0, static_cast<int>(indices.size()));
}

void Bvh::QueryPairs(std::vector<PotentialPair>& outPairs) const {
    outPairs.clear();
    if (m_root < 0) {
        return;
    }

    std::stack<std::pair<int, int>> stack;
    stack.push({m_root, m_root});

    while (!stack.empty()) {
        auto [a, b] = stack.top();
        stack.pop();

        if (a == b) {
            const Node& node = m_nodes[a];
            if (node.IsLeaf()) {
                continue;
            }
            stack.push({node.left, node.left});
            stack.push({node.right, node.right});
            stack.push({node.left, node.right});
            continue;
        }

        const Node& nodeA = m_nodes[a];
        const Node& nodeB = m_nodes[b];

        if (!nodeA.bounds.Overlaps(nodeB.bounds)) {
            continue;
        }

        if (nodeA.IsLeaf() && nodeB.IsLeaf()) {
            uint32_t indexA = static_cast<uint32_t>(nodeA.bodyIndex);
            uint32_t indexB = static_cast<uint32_t>(nodeB.bodyIndex);
            if (indexA == indexB) {
                continue;
            }
            if (indexA > indexB) {
                std::swap(indexA, indexB);
            }
            outPairs.push_back(PotentialPair{indexA, indexB});
            continue;
        }

        float perimeterA = nodeA.bounds.Perimeter();
        float perimeterB = nodeB.bounds.Perimeter();

        if (nodeB.IsLeaf() || (!nodeA.IsLeaf() && perimeterA >= perimeterB)) {
            stack.push({nodeA.left, b});
            stack.push({nodeA.right, b});
        } else {
            stack.push({a, nodeB.left});
            stack.push({a, nodeB.right});
        }
    }
}

void Bvh::GetDebugNodes(std::vector<DebugNode>& outNodes) const {
    outNodes.clear();
    outNodes.reserve(m_nodes.size());

    for (const Node& node : m_nodes) {
        DebugNode debugNode{};
        debugNode.bounds = node.bounds;
        debugNode.isLeaf = node.IsLeaf();
        debugNode.bodyIndex = node.bodyIndex;
        outNodes.push_back(debugNode);
    }
}

int Bvh::BuildRecursive(const BodyStorage& bodies, std::vector<uint32_t>& indices, int start, int end) {
    int nodeIndex = static_cast<int>(m_nodes.size());
    m_nodes.push_back(Node{});

    int count = end - start;
    if (count == 1) {
        uint32_t bodyIndex = indices[start];
        Node& node = m_nodes[nodeIndex];
        node.bodyIndex = static_cast<int>(bodyIndex);
        node.bounds = bodies.Bounds(bodyIndex);
        return nodeIndex;
    }

    Aabb bounds = ComputeBounds(bodies, indices, start, end);
    Vec2 extent = bounds.max - bounds.min;
    int axis = extent.x > extent.y ? 0 : 1;

    int mid = start + count / 2;
    std::nth_element(indices.begin() + start, indices.begin() + mid, indices.begin() + end,
        [&](uint32_t lhs, uint32_t rhs) {
            Vec2 centerL = bodies.Bounds(lhs).Center();
            Vec2 centerR = bodies.Bounds(rhs).Center();
            return AxisValue(centerL, axis) < AxisValue(centerR, axis);
        });

    int left = BuildRecursive(bodies, indices, start, mid);
    int right = BuildRecursive(bodies, indices, mid, end);

    Node& node = m_nodes[nodeIndex];
    node.left = left;
    node.right = right;
    node.bounds = Aabb::Merge(m_nodes[left].bounds, m_nodes[right].bounds);

    return nodeIndex;
}

Aabb Bvh::ComputeBounds(const BodyStorage& bodies, const std::vector<uint32_t>& indices, int start, int end) const {
    Aabb bounds = bodies.Bounds(indices[start]);
    for (int i = start + 1; i < end; ++i) {
        bounds = Aabb::Merge(bounds, bodies.Bounds(indices[i]));
    }
    return bounds;
}

} // namespace physics
