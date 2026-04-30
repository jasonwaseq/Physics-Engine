#pragma once

#include <vector>

#include "physics/Aabb.h"
#include "physics/BodyDef.h"
#include "physics/Types.h"

namespace physics {

class BodyStorage {
public:
    BodyHandle CreateBody(const BodyDef& def);
    void DestroyBody(BodyHandle handle);

    bool IsAlive(BodyHandle handle) const;
    bool IsAliveIndex(uint32_t index) const;
    size_t Size() const { return m_positions.size(); }

    Vec2& Position(uint32_t index) { return m_positions[index]; }
    const Vec2& Position(uint32_t index) const { return m_positions[index]; }
    float& Rotation(uint32_t index) { return m_rotations[index]; }
    float Rotation(uint32_t index) const { return m_rotations[index]; }
    Vec2& LinearVelocity(uint32_t index) { return m_linearVelocity[index]; }
    const Vec2& LinearVelocity(uint32_t index) const { return m_linearVelocity[index]; }
    float& AngularVelocity(uint32_t index) { return m_angularVelocity[index]; }
    float AngularVelocity(uint32_t index) const { return m_angularVelocity[index]; }
    Vec2& Force(uint32_t index) { return m_forces[index]; }
    float& Torque(uint32_t index) { return m_torques[index]; }
    float InvMass(uint32_t index) const { return m_invMass[index]; }
    float InvInertia(uint32_t index) const { return m_invInertia[index]; }
    BodyType Type(uint32_t index) const { return m_types[index]; }
    Shape& ShapeAt(uint32_t index) { return m_shapes[index]; }
    const Shape& ShapeAt(uint32_t index) const { return m_shapes[index]; }
    Aabb& Bounds(uint32_t index) { return m_aabbs[index]; }
    const Aabb& Bounds(uint32_t index) const { return m_aabbs[index]; }

    uint32_t Generation(uint32_t index) const { return m_generations[index]; }
    BodyHandle HandleFromIndex(uint32_t index) const { return BodyHandle{index, m_generations[index]}; }

private:
    std::vector<Vec2> m_positions;
    std::vector<float> m_rotations;
    std::vector<Vec2> m_linearVelocity;
    std::vector<float> m_angularVelocity;
    std::vector<Vec2> m_forces;
    std::vector<float> m_torques;
    std::vector<float> m_invMass;
    std::vector<float> m_invInertia;
    std::vector<BodyType> m_types;
    std::vector<Shape> m_shapes;
    std::vector<Aabb> m_aabbs;
    std::vector<uint32_t> m_generations;
    std::vector<uint8_t> m_alive;
    std::vector<uint32_t> m_freeList;
};

} // namespace physics
