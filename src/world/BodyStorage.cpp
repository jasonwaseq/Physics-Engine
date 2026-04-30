#include "physics/BodyStorage.h"

#include <algorithm>

namespace physics {

namespace {

float ComputeInertia(const Shape& shape, float mass) {
    if (mass <= 0.0f) {
        return 0.0f;
    }

    switch (shape.type) {
    case ShapeType::Circle: {
        float r = shape.radius;
        return 0.5f * mass * r * r;
    }
    case ShapeType::Box: {
        float w = shape.halfExtents.x * 2.0f;
        float h = shape.halfExtents.y * 2.0f;
        return (mass / 12.0f) * (w * w + h * h);
    }
    default:
        return 0.0f;
    }
}

} // namespace

BodyHandle BodyStorage::CreateBody(const BodyDef& def) {
    uint32_t index = 0;
    if (!m_freeList.empty()) {
        index = m_freeList.back();
        m_freeList.pop_back();
    } else {
        index = static_cast<uint32_t>(m_positions.size());
        m_positions.emplace_back();
        m_rotations.emplace_back();
        m_linearVelocity.emplace_back();
        m_angularVelocity.emplace_back();
        m_forces.emplace_back();
        m_torques.emplace_back();
        m_invMass.emplace_back();
        m_invInertia.emplace_back();
        m_types.emplace_back();
        m_shapes.emplace_back();
        m_aabbs.emplace_back();
        m_generations.emplace_back(0);
        m_alive.emplace_back(static_cast<uint8_t>(0));
    }

    m_positions[index] = def.position;
    m_rotations[index] = def.rotation;
    m_linearVelocity[index] = def.linearVelocity;
    m_angularVelocity[index] = def.angularVelocity;
    m_forces[index] = Vec2{0.0f, 0.0f};
    m_torques[index] = 0.0f;
    m_types[index] = def.type;
    m_shapes[index] = def.shape;
    m_alive[index] = static_cast<uint8_t>(1);

    float mass = def.mass;
    if (def.type != BodyType::Dynamic) {
        mass = 0.0f;
    } else if (mass <= 0.0f) {
        mass = 1.0f;
    }

    float inertia = def.inertia;
    if (inertia <= 0.0f) {
        inertia = ComputeInertia(def.shape, mass);
    }

    if (def.fixedRotation || def.type != BodyType::Dynamic) {
        inertia = 0.0f;
    }

    m_invMass[index] = (mass > 0.0f) ? 1.0f / mass : 0.0f;
    m_invInertia[index] = (inertia > 0.0f) ? 1.0f / inertia : 0.0f;

    BodyHandle handle{index, m_generations[index]};
    return handle;
}

void BodyStorage::DestroyBody(BodyHandle handle) {
    if (!IsAlive(handle)) {
        return;
    }

    ++m_generations[handle.index];
    m_alive[handle.index] = static_cast<uint8_t>(0);
    m_freeList.push_back(handle.index);
}

bool BodyStorage::IsAlive(BodyHandle handle) const {
    if (!handle.IsValid() || handle.index >= m_generations.size()) {
        return false;
    }
    return m_generations[handle.index] == handle.generation && m_alive[handle.index] != 0;
}

bool BodyStorage::IsAliveIndex(uint32_t index) const {
    if (index >= m_generations.size()) {
        return false;
    }
    return m_alive[index] != 0;
}

} // namespace physics
